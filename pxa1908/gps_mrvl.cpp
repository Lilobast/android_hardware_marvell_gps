/*
 * Copyright (C) 2016 The CyanogenMod Project
 *               2017 The LineageOS Project
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <hardware/gps.h>
#include <utils/Log.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dlfcn.h>
#include <stddef.h>
#include <stdint.h>
#include <link.h>
#include <sys/mman.h>
#include <unistd.h>
#include <time.h>

#define GPS_LIB_PATH "/system/lib/libagps_hal.so"

static void* libagps_hal = NULL;
static GpsInterface* gpsInterface = NULL;
static GpsInterface* (*gps_get_hardware_interface)();


// Size of GpsCallbacks in Lollipop (before set_system_info_cb / gnss_sv_status_cb).
#define L_GPS_CALLBACKS_SIZE offsetof(GpsCallbacks, set_system_info_cb)

static GpsInterface wrappedInterface;
static GpsCallbacks legacyCallbacks;
static int (*stock_init)(GpsCallbacks* callbacks);
static gnss_sv_status_callback framework_gnss_sv_status_cb;
static gps_sv_status_callback framework_sv_status_cb;

/*
 * libagps_hal reports satellites in Marvell's own variant of the L GpsSvStatus: each record is
 * 24 bytes (AOSP's GpsSvInfo is 20) with a trailing "used in fix" word, and the masks follow 32
 * such records (mrvlGpsHsmUpdateSvStatus builds 788 bytes). Read as the AOSP layout, every record
 * after the first is shifted, so apps saw satellite numbers like 13107 or 26214 (halves of floats)
 * and never a satellite with ephemeris or used in a fix. Convert it to GnssSvStatus.
 * PRN numbering: GPS 1-32, GLONASS 65-88 (channel + 64), SBAS 33-51 (PRN - 87), QZSS 193-197.
 */
struct mrvl_sv_info {
    int32_t size;       // 24
    int32_t prn;
    float snr;
    float elevation;
    float azimuth;
    int32_t used;       // set for GLONASS/QZSS; GPS uses used_in_fix_mask
};
#define MRVL_MAX_SVS 32
struct mrvl_sv_status {
    int32_t size;       // 788
    int32_t num_svs;
    struct mrvl_sv_info sv_list[MRVL_MAX_SVS];
    uint32_t ephemeris_mask;
    uint32_t almanac_mask;
    uint32_t used_in_fix_mask;
};
static_assert(sizeof(struct mrvl_sv_status) == 788, "Marvell GpsSvStatus layout");

static void mrvl_sv_status_cb(GpsSvStatus* legacy)
{
    const struct mrvl_sv_status* in = (const struct mrvl_sv_status*)legacy;
    if (in == NULL)
        return;
    if (in->size != (int32_t)sizeof(struct mrvl_sv_status) || framework_gnss_sv_status_cb == NULL) {
        // Not the layout this was written for: pass it on untouched.
        if (framework_sv_status_cb)
            framework_sv_status_cb(legacy);
        return;
    }

    GnssSvStatus out;
    memset(&out, 0, sizeof(out));
    out.size = sizeof(out);
    int n = in->num_svs;
    if (n < 0)
        n = 0;
    if (n > MRVL_MAX_SVS)
        n = MRVL_MAX_SVS;
    for (int i = 0; i < n; i++) {
        const struct mrvl_sv_info* sv = &in->sv_list[i];
        if (sv->size != (int32_t)sizeof(struct mrvl_sv_info) || sv->prn <= 0)
            continue;
        GnssSvInfo* o = &out.gnss_sv_list[out.num_svs];
        o->size = sizeof(*o);
        o->c_n0_dbhz = sv->snr;
        o->elevation = sv->elevation;
        o->azimuth = sv->azimuth;
        o->flags = GNSS_SV_FLAGS_NONE;
        int prn = sv->prn;
        if (prn >= 1 && prn <= 32) {
            uint32_t bit = 1u << (prn - 1);
            o->svid = prn;
            o->constellation = GNSS_CONSTELLATION_GPS;
            if (in->ephemeris_mask & bit) o->flags |= GNSS_SV_FLAGS_HAS_EPHEMERIS_DATA;
            if (in->almanac_mask & bit) o->flags |= GNSS_SV_FLAGS_HAS_ALMANAC_DATA;
            if (in->used_in_fix_mask & bit) o->flags |= GNSS_SV_FLAGS_USED_IN_FIX;
        } else {
            if (prn >= 65 && prn <= 88) {
                o->svid = prn - 64;
                o->constellation = GNSS_CONSTELLATION_GLONASS;
            } else if (prn >= 33 && prn <= 64) {
                o->svid = prn + 87;
                o->constellation = GNSS_CONSTELLATION_SBAS;
            } else if (prn >= 193 && prn <= 200) {
                o->svid = prn;
                o->constellation = GNSS_CONSTELLATION_QZSS;
            } else {
                continue;
            }
            if (sv->used) o->flags |= GNSS_SV_FLAGS_USED_IN_FIX;
        }
        out.num_svs++;
    }

    static int64_t last_log;
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    if (ts.tv_sec - last_log >= 30) {
        last_log = ts.tv_sec;
        ALOGI("sv status: %d of %d records, eph %08x alm %08x used %08x",
              out.num_svs, in->num_svs, in->ephemeris_mask, in->almanac_mask, in->used_in_fix_mask);
    }
    framework_gnss_sv_status_cb(&out);
}

static int wrapper_init(GpsCallbacks* callbacks)
{
    memset(&legacyCallbacks, 0, sizeof(legacyCallbacks));
    memcpy(&legacyCallbacks, callbacks, L_GPS_CALLBACKS_SIZE);
    legacyCallbacks.size = L_GPS_CALLBACKS_SIZE;
    framework_sv_status_cb = callbacks->sv_status_cb;
    framework_gnss_sv_status_cb = callbacks->size > (size_t)offsetof(GpsCallbacks, gnss_sv_status_cb)
            ? callbacks->gnss_sv_status_cb : NULL;
    legacyCallbacks.sv_status_cb = mrvl_sv_status_cb;
    int ret = stock_init(&legacyCallbacks);
    ALOGI("init with legacy GpsCallbacks (%zu bytes) -> %d", (size_t)L_GPS_CALLBACKS_SIZE, ret);
    return ret;
}


/*
 * libagps_hal's postCorrIntCohAccS (ARM NEON, acc[i] += in[i] on int16 lanes) is software-pipelined:
 * it loads the next 32 bytes of both buffers before testing the loop counter, so it always reads
 * 32 bytes past their ends. When a buffer ends exactly at the end of a malloc chunk the read hits an
 * unmapped page and system_server dies (thread ACQ_POST, pc libagps_hal+0x372634).
 * The function is only called through the PLT, so point its GOT slot at a bounded C version.
 */
static void safe_postCorrIntCohAccS(int16_t* acc, const int16_t* in, int words)
{
    // words = count of 32-bit words (2 x int16 each); the NEON loop handles 8 words per step.
    for (int i = 0; i < words * 2; i++)
        acc[i] = (int16_t)(acc[i] + in[i]);
}

struct got_hook {
    const char* lib;
    const char* sym;
    void* repl;
    int done;
};

static int got_hook_cb(struct dl_phdr_info* info, size_t, void* data)
{
    struct got_hook* h = (struct got_hook*)data;
    if (info->dlpi_name == NULL || strstr(info->dlpi_name, h->lib) == NULL)
        return 0;

    ElfW(Addr) base = info->dlpi_addr;
    const ElfW(Dyn)* dyn = NULL;
    ElfW(Addr) relro_start = 0, relro_end = 0;
    for (int i = 0; i < info->dlpi_phnum; i++) {
        const ElfW(Phdr)* ph = &info->dlpi_phdr[i];
        if (ph->p_type == PT_DYNAMIC)
            dyn = (const ElfW(Dyn)*)(base + ph->p_vaddr);
        else if (ph->p_type == PT_GNU_RELRO) {
            relro_start = base + ph->p_vaddr;
            relro_end = relro_start + ph->p_memsz;
        }
    }
    if (dyn == NULL)
        return 1;

    const ElfW(Sym)* symtab = NULL;
    const char* strtab = NULL;
    const ElfW(Rel)* jmprel = NULL;
    size_t jmprel_size = 0;
    for (; dyn->d_tag != DT_NULL; dyn++) {
        switch (dyn->d_tag) {
        case DT_SYMTAB:   symtab = (const ElfW(Sym)*)(base + dyn->d_un.d_ptr); break;
        case DT_STRTAB:   strtab = (const char*)(base + dyn->d_un.d_ptr); break;
        case DT_JMPREL:   jmprel = (const ElfW(Rel)*)(base + dyn->d_un.d_ptr); break;
        case DT_PLTRELSZ: jmprel_size = dyn->d_un.d_val; break;
        }
    }
    if (symtab == NULL || strtab == NULL || jmprel == NULL)
        return 1;

    long page = sysconf(_SC_PAGESIZE);
    for (size_t i = 0; i < jmprel_size / sizeof(ElfW(Rel)); i++) {
        const char* name = strtab + symtab[ELF32_R_SYM(jmprel[i].r_info)].st_name;
        if (strcmp(name, h->sym) != 0)
            continue;
        void** slot = (void**)(base + jmprel[i].r_offset);
        void* pg = (void*)((ElfW(Addr))slot & ~(page - 1));
        bool in_relro = (ElfW(Addr))slot >= relro_start && (ElfW(Addr))slot < relro_end;
        if (in_relro && mprotect(pg, page, PROT_READ | PROT_WRITE) != 0) {
            ALOGE("hook %s: mprotect rw failed", h->sym);
            return 1;
        }
        *slot = h->repl;
        if (in_relro)
            mprotect(pg, page, PROT_READ);
        h->done = 1;
        ALOGI("hook %s: GOT slot %p -> %p", h->sym, slot, h->repl);
        return 1;
    }
    ALOGE("hook %s: no PLT relocation found", h->sym);
    return 1;
}

/*
 * The M3 coprocessor writes acquisition results by DMA into a cached ION buffer, and libagps_hal
 * calls mvmem_sync_range(fd, off, size, CPU_READ) before reading each result. This kernel's ION
 * keeps a per-buffer state: CPU_READ only invalidates the cache while the buffer is not marked
 * CPU_VALID, then marks it CPU_VALID. Nothing tells ION that the M3 wrote again (the L stack did not
 * need to), so from the second result on the CPU read stale cache lines: every search came back with
 * snr 0 and "ACQPOST: Some data lost". Report the device write first (DMA_WRITE clears CPU_VALID
 * and invalidates the range), so each CPU_READ sees the M3's data.
 */
#define ION_BUFFER_NOTIFY_DMA_WRITE 2
#define ION_BUFFER_NOTIFY_CPU_READ  4
static int (*real_mvmem_sync_range)(int fd, int offset, int size, int note);

/*
 * The engine also reads parts of the buffer it never syncs (it skips the sync when a range wraps,
 * "chain mem flush overbound"). A test kernel that invalidated the whole 16 MB buffer every 3 s made
 * satellites appear (an uncached buffer instead made each search ~50x slower). So also invalidate
 * the whole buffer, at most once a second.
 */
#define ACQ_BUF_SIZE (16 * 1024 * 1024)
static int64_t last_full_sync_ns;

static int64_t now_ns()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static int dma_aware_mvmem_sync_range(int fd, int offset, int size, int note)
{
    if (note == ION_BUFFER_NOTIFY_CPU_READ) {
        int64_t now = now_ns();
        if (now - last_full_sync_ns > 1000000000LL) {
            last_full_sync_ns = now;
            real_mvmem_sync_range(fd, 0, ACQ_BUF_SIZE, ION_BUFFER_NOTIFY_DMA_WRITE);
        } else {
            real_mvmem_sync_range(fd, offset, size, ION_BUFFER_NOTIFY_DMA_WRITE);
        }
    }
    return real_mvmem_sync_range(fd, offset, size, note);
}

/*
 * Sys_Init opens <log dir>/agpsdatain.dat ("wb") and passes the FILE* to ftell without a NULL
 * check. When the directory cannot be written (seen once on the first boot after a /data wipe)
 * bionic aborts the GNSS service: "FORTIFY: ftello: null FILE*". Report an error instead; the
 * caller then skips writing the header.
 */
static long safe_ftell(FILE* fp)
{
    if (fp == NULL) {
        ALOGW("libagps_hal: ftell on a file that failed to open");
        return -1;
    }
    return ftell(fp);
}

static void hook_vendor_bugs()
{
    struct got_hook f = { "libagps_hal.so", "ftell", (void*)safe_ftell, 0 };
    dl_iterate_phdr(got_hook_cb, &f);
    if (!f.done)
        ALOGE("ftell not hooked: a missing GPS log file aborts the GNSS service");

    struct got_hook h = { "libagps_hal.so", "postCorrIntCohAccS", (void*)safe_postCorrIntCohAccS, 0 };
    dl_iterate_phdr(got_hook_cb, &h);
    if (!h.done)
        ALOGE("postCorrIntCohAccS not hooked: GPS may crash system_server");

    void* mvmem = dlopen("libmvmem.so", RTLD_NOW | RTLD_NOLOAD);
    if (mvmem != NULL)
        real_mvmem_sync_range = (int (*)(int, int, int, int))dlsym(mvmem, "mvmem_sync_range");
    if (real_mvmem_sync_range == NULL) {
        ALOGE("mvmem_sync_range not found: GPS results may be read from stale cache");
        return;
    }
    struct got_hook m = { "libagps_hal.so", "mvmem_sync_range", (void*)dma_aware_mvmem_sync_range, 0 };
    dl_iterate_phdr(got_hook_cb, &m);
    if (!m.done)
        ALOGE("mvmem_sync_range not hooked: GPS results may be read from stale cache");

}

const GpsInterface* gps_get_gps_interface(struct gps_device_t* dev)
{
    if( gpsInterface == NULL )
    {
        ALOGI("Using 32bits GPS lib");
        ALOGI("full_path of gps lib is : %s", GPS_LIB_PATH);
        libagps_hal = dlopen(GPS_LIB_PATH, RTLD_LOCAL);
        if( libagps_hal == NULL )
        {
            ALOGE("dlopen failed: %s", dlerror());
            return NULL;
        }
        hook_vendor_bugs();
        gps_get_hardware_interface = (GpsInterface* (*)())dlsym(libagps_hal, "gps_get_hardware_interface");
        if( gps_get_hardware_interface == NULL )
        {
            ALOGE("Symbol 'gps_get_hardware_interface' was not found in %s", GPS_LIB_PATH);
        }
        else
        {
            gpsInterface = gps_get_hardware_interface();
            ALOGI("Looking for GPS hardware ...");
            if( gpsInterface != NULL )
            {
                ALOGI("GPS hardware found on this device");
                // Hand out a copy whose init() adapts the callback struct for the L HAL.
                wrappedInterface = *gpsInterface;
                stock_init = gpsInterface->init;
                wrappedInterface.init = wrapper_init;
                gpsInterface = &wrappedInterface;
            }
            else
            {
                ALOGE("Error: no GPS hardware on this device");
            }
        }
    }
    return gpsInterface;
}

static int mrvl_open_gps(const struct hw_module_t* module, char const* name,
        struct hw_device_t** device)
{
    struct gps_device_t *dev = (struct gps_device_t *) malloc(sizeof(struct gps_device_t));

    if(dev == NULL)
        return -1;

    memset(dev, 0, sizeof(*dev));

    dev->common.tag = HARDWARE_DEVICE_TAG;
    dev->common.version = 0;
    dev->common.module = (struct hw_module_t*)module;
    dev->get_gps_interface = gps_get_gps_interface;

    *device = (struct hw_device_t*)dev;
    return 0;
}

static struct hw_module_methods_t gps_module_methods = {
    .open = mrvl_open_gps
};

struct hw_module_t HAL_MODULE_INFO_SYM = {
    .tag = HARDWARE_MODULE_TAG,
    .module_api_version = 1,
    .hal_api_version = 0,
    .id = GPS_HARDWARE_MODULE_ID,
    .name = "MRVL GPS Module",
    .author = "Nemirtingas (Maxime P)",
    .methods = &gps_module_methods,
};
