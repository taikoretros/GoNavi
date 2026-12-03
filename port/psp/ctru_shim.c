/*
 * ctru_shim.c  --  PSP versions of the libctru calls declared in compat/3ds.h, plus
 * poll() and the sdmc:/ path translation.
 *
 * Paths: the shared modules use "sdmc:/3ds_google_maps/...". The link wraps fopen,
 * stat, mkdir, opendir, remove, rename and unlink (-Wl,--wrap=...) so those paths
 * land on the Memory Stick at "ms0:/3ds_google_maps/...", the same layout as the
 * 3DS SD card. A folder copied from the 3DS card works as it is.
 */
#include "3ds.h"
#include "ctru_shim.h"
#include "logging.h"
#include "app_info.h"
#define ctru_log log_write

#include <pspkernel.h>
#include <pspthreadman.h>
#include <pthread.h>
#include <pspaudio.h>
#include <psputility.h>
#include <pspnet_apctl.h>
#include <arpa/inet.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

/* ---- time ---------------------------------------------------------------- */

u64 osGetTime(void) {
    return (u64)sceKernelGetSystemTimeWide() / 1000u;
}

void svcSleepThread(s64 ns) {
    if (ns <= 0) { sceKernelDelayThread(0); return; }
    s64 us = ns / 1000;
    if (us < 1) us = 1;
    if (us > 0x7FFFFFFF) us = 0x7FFFFFFF;
    sceKernelDelayThread((SceUInt)us);
}

/* ---- threads ------------------------------------------------------------- */

/*
 * Threads are pthreads: newlib and libcglue keep per-thread state (errno, the
 * reentrancy struct, socket descriptors) for pthreads, and code on a bare kernel
 * thread broke inside the socket calls. The PSP priority is set from inside the
 * thread once it runs.
 */
struct CtruThread {
    pthread_t   pt;
    ThreadFunc  entry;
    void       *arg;
    int         psp_prio;
    volatile bool detached;
    volatile bool finished;
};

static void *thread_trampoline(void *p) {
    struct CtruThread *t = (struct CtruThread *)p;
    sceKernelChangeThreadPriority(0, t->psp_prio);
    t->entry(t->arg);
    t->finished = true;
    if (t->detached) free(t);
    return NULL;
}

Thread threadCreate(ThreadFunc entry, void *arg, size_t stack_size, int prio, int core_id, bool detached) {
    (void)core_id;
    struct CtruThread *t = (struct CtruThread *)calloc(1, sizeof(*t));
    if (!t) return NULL;
    t->entry = entry;
    t->arg = arg;
    t->detached = detached;
    /* 3DS: main 0x30, lower number runs first. PSP user main is 32. */
    int p = 32 + (prio - 0x30);
    if (p < 18) p = 18;
    if (p > 100) p = 100;
    t->psp_prio = p;
    /* curl + mbedTLS handshakes need far more stack than the 3DS threads ask for. */
    if (stack_size < 128 * 1024) stack_size = 128 * 1024;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, stack_size);
    if (detached) pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    int rc = pthread_create(&t->pt, &attr, thread_trampoline, t);
    pthread_attr_destroy(&attr);
    if (rc != 0) {
        ctru_log("[CTRU] thread create failed %d (stack %u, prio %d, free %u)\n", rc,
                 (unsigned)stack_size, p, (unsigned)sceKernelTotalFreeMemSize());
        free(t);
        return NULL;
    }
    return detached ? (Thread)1 : t;   /* a detached handle must not be used */
}

Result threadJoin(Thread t, u64 timeout_ns) {
    if (!t || t == (Thread)1) return -1;
    if (timeout_ns != UINT64_MAX) {
        u64 waited = 0;
        while (!t->finished && waited < timeout_ns) {
            sceKernelDelayThread(5000);
            waited += 5000000ULL;
        }
        if (!t->finished) return -1;
    }
    pthread_join(t->pt, NULL);
    t->finished = true;
    return 0;
}

void threadFree(Thread t) {
    if (!t || t == (Thread)1) return;
    if (!t->finished) {
        /* libctru requires a joined thread; treat a live one as detached. */
        pthread_detach(t->pt);
        t->detached = true;
        return;
    }
    free(t);
}

void threadDetach(Thread t) {
    if (!t || t == (Thread)1) return;
    pthread_detach(t->pt);
    if (t->finished) { free(t); return; }
    t->detached = true;
}

/* ---- LightLock / LightEvent --------------------------------------------- */

static SceUID make_sema(int init, int max) {
    return sceKernelCreateSema("ctru_sema", 0, init, max, NULL);
}

void LightLock_Init(LightLock *lock) {
    if (lock->sema > 0) return;
    lock->sema = make_sema(1, 1);
}

void LightLock_Lock(LightLock *lock) {
    if (lock->sema <= 0) LightLock_Init(lock);
    sceKernelWaitSema(lock->sema, 1, NULL);
}

int LightLock_TryLock(LightLock *lock) {
    if (lock->sema <= 0) LightLock_Init(lock);
    return sceKernelPollSema(lock->sema, 1) < 0 ? 1 : 0;
}

void LightLock_Unlock(LightLock *lock) {
    if (lock->sema > 0) sceKernelSignalSema(lock->sema, 1);
}

void LightEvent_Init(LightEvent *e, ResetType reset_type) {
    e->reset_type = reset_type;
    e->state = 0;
    if (e->sema <= 0) e->sema = make_sema(0, 1);
}

void LightEvent_Clear(LightEvent *e) {
    e->state = 0;
    if (e->sema > 0) sceKernelPollSema(e->sema, 1);
}

void LightEvent_Signal(LightEvent *e) {
    if (e->sema <= 0) LightEvent_Init(e, RESET_ONESHOT);
    e->state = 1;
    sceKernelSignalSema(e->sema, 1);   /* fails harmlessly when already signalled */
}

void LightEvent_Wait(LightEvent *e) {
    if (e->sema <= 0) LightEvent_Init(e, RESET_ONESHOT);
    if (e->reset_type == RESET_STICKY && e->state) return;
    sceKernelWaitSema(e->sema, 1, NULL);
    if (e->reset_type == RESET_STICKY) sceKernelSignalSema(e->sema, 1);
    else e->state = 0;
}

int LightEvent_TryWait(LightEvent *e) {
    if (e->sema <= 0) return 0;
    if (e->reset_type == RESET_STICKY) return e->state;
    if (sceKernelPollSema(e->sema, 1) < 0) return 0;
    e->state = 0;
    return 1;
}

/* ---- network services ---------------------------------------------------- */

Result socInit(u32 *context_addr, u32 context_size) { (void)context_addr; (void)context_size; return 0; }
Result socExit(void) { return 0; }
Result acInit(void) { return 0; }
void acExit(void) {}

Result ACU_GetWifiStatus(u32 *out) {
    int state = 0;
    if (sceNetApctlGetState(&state) < 0) state = 0;
    *out = state == PSP_NET_APCTL_STATE_GOT_IP ? 1 : 0;
    return 0;
}

long gethostid(void) {
    union SceNetApctlInfo info;
    memset(&info, 0, sizeof(info));
    if (sceNetApctlGetInfo(PSP_NET_APCTL_INFO_IP, &info) < 0) return 0;
    return (long)inet_addr(info.ip);
}

/* ---- memory -------------------------------------------------------------- */

void *linearAlloc(size_t size) { return memalign(64, size ? size : 1); }
void linearFree(void *mem) { free(mem); }
Result GSPGPU_FlushDataCache(const void *adr, u32 size) {
    sceKernelDcacheWritebackRange(adr, size);
    return 0;
}

/* ---- csnd on the PSP's audio hardware ------------------------------------ */
/*
 * One mixer thread owns a stereo 44.1 kHz output channel and mixes the csnd
 * channels the app plays (beeps on 8, voice on 9). Each csnd channel plays mono
 * PCM16 at its own rate, resampled with a fixed-point step.
 */

#define MIX_CHANNELS 32
#define MIX_FRAMES   512
#define MIX_RATE     44100

typedef struct {
    const int16_t *data;
    u32 frames;
    u32 pos_fp;     /* 16.16 */
    u32 step_fp;
    int vol;        /* 0..256 */
    volatile bool playing;
} MixChan;

static MixChan g_mix[MIX_CHANNELS];
static SceUID g_mix_thread = -1;
static int g_mix_users = 0;
static volatile bool g_mix_stop = false;
static int16_t __attribute__((aligned(64))) g_mix_buf[2][MIX_FRAMES * 2];

static int mix_thread(SceSize args, void *argp) {
    (void)args; (void)argp;
    int ch = sceAudioChReserve(PSP_AUDIO_NEXT_CHANNEL, MIX_FRAMES, PSP_AUDIO_FORMAT_STEREO);
    if (ch < 0) return 0;
    int which = 0;
    while (!g_mix_stop) {
        int16_t *out = g_mix_buf[which];
        which ^= 1;
        static int32_t acc[MIX_FRAMES];
        memset(acc, 0, sizeof(acc));
        bool any = false;
        for (int c = 0; c < MIX_CHANNELS; c++) {
            MixChan *m = &g_mix[c];
            if (!m->playing || !m->data) continue;
            any = true;
            for (int i = 0; i < MIX_FRAMES; i++) {
                u32 idx = m->pos_fp >> 16;
                if (idx >= m->frames) { m->playing = false; break; }
                acc[i] += (m->data[idx] * m->vol) >> 8;
                m->pos_fp += m->step_fp;
            }
        }
        if (!any) {
            /* Nothing to play: keep the channel fed with silence at low cost. */
            memset(out, 0, sizeof(g_mix_buf[0]));
        } else {
            for (int i = 0; i < MIX_FRAMES; i++) {
                int32_t v = acc[i];
                if (v > 32767) v = 32767;
                if (v < -32768) v = -32768;
                out[i * 2] = out[i * 2 + 1] = (int16_t)v;
            }
        }
        sceAudioOutputBlocking(ch, PSP_AUDIO_VOLUME_MAX, out);
    }
    sceAudioChRelease(ch);
    return 0;
}

Result csndInit(void) {
    if (g_mix_users++ > 0) return 0;
    g_mix_stop = false;
    g_mix_thread = sceKernelCreateThread("csnd_mixer", mix_thread, 0x12, 0x4000, PSP_THREAD_ATTR_USER, NULL);
    if (g_mix_thread < 0) { g_mix_users = 0; return -1; }
    sceKernelStartThread(g_mix_thread, 0, NULL);
    return 0;
}

void csndExit(void) {
    if (g_mix_users <= 0 || --g_mix_users > 0) return;
    g_mix_stop = true;
    if (g_mix_thread >= 0) {
        SceUInt timeout = 500000;
        sceKernelWaitThreadEnd(g_mix_thread, &timeout);
        sceKernelDeleteThread(g_mix_thread);
        g_mix_thread = -1;
    }
}

Result csndPlaySound(int chn, u32 flags, u32 rate, float vol, float pan, void *data0, void *data1, u32 size) {
    (void)pan; (void)data1;
    if (chn < 0 || chn >= MIX_CHANNELS || !data0) return -1;
    if (!(flags & SOUND_FORMAT_16BIT)) return -1;
    MixChan *m = &g_mix[chn];
    m->playing = false;
    m->data = (const int16_t *)data0;
    m->frames = size / 2;
    m->pos_fp = 0;
    m->step_fp = (u32)(((u64)rate << 16) / MIX_RATE);
    int v = (int)(vol * 256.0f);
    m->vol = v < 0 ? 0 : v > 256 ? 256 : v;
    m->playing = true;
#ifdef EMU_TEST
    ctru_log("[CSND] ch %d: %u samples at %u Hz\n", chn, (unsigned)m->frames, (unsigned)rate);
#endif
    return 0;
}

void CSND_SetPlayState(u32 channel, u32 value) {
    if (channel < MIX_CHANNELS && value == 0) g_mix[channel].playing = false;
}

void CSND_SetVol(u32 channel, u32 chnVolumes, u32 capVolumes) {
    (void)capVolumes;
    if (channel >= MIX_CHANNELS) return;
    u32 left = chnVolumes & 0xFFFF;   /* 0x8000 is full scale */
    int v = (int)((left * 256u) / 0x8000u);
    g_mix[channel].vol = v > 256 ? 256 : v;
}

Result csndExecCmds(bool waitDone) { (void)waitDone; return 0; }

/* ---- select() and poll() ------------------------------------------------- */
/*
 * libcglue's select() loops until its timeout even when the network stack says a
 * socket is ready (seen in PPSSPP with a non-blocking connect), so the NMEA link
 * and the HTTPS GPS server never saw a connection. select() is wrapped and, with
 * poll(), asks the stack about one socket at a time with a zero timeout, trusting
 * the return value rather than the returned set. Sockets are cglue descriptors:
 * __descriptormap[fd] holds the stack's socket id at offset 0 and the type at 16.
 */

#include <pspnet_inet.h>

#define CGLUE_FD_MAX       64
#define CGLUE_TYPE_SOCKET  3
extern void *__descriptormap[];

static int fd_to_sock(int fd) {
    if (fd < 0 || fd >= CGLUE_FD_MAX) return -1;
    const uint8_t *d = (const uint8_t *)__descriptormap[fd];
    if (!d || d[16] != CGLUE_TYPE_SOCKET) return -1;
    return (int)*(const uint32_t *)d;
}

/* 1 if the socket is ready for reading (write = false) or writing. */
static int sock_ready(int sock, bool write) {
    /* The stack's fd_set holds 256 sockets (32 bytes), newlib's only 64 (8 bytes),
     * and the stack writes the whole set back: a newlib fd_set on the stack got
     * overrun and the return address with it. 1024 bits leaves room to spare. */
    uint32_t set[32];
    if (sock < 0 || sock >= 1024) return 0;
    memset(set, 0, sizeof set);
    set[sock >> 5] |= 1u << (sock & 31);
    SceNetInetTimeval tv = { 0, 0 };
    int r = sceNetInetSelect(sock + 1, write ? NULL : (fd_set *)set, write ? (fd_set *)set : NULL, NULL, &tv);
    return r > 0;
}

static int wait_step(u64 start, int timeout_ms) {
    if (timeout_ms == 0) return 0;
    if (timeout_ms > 0 && (int)(osGetTime() - start) >= timeout_ms) return 0;
    sceKernelDelayThread(4000);
    return 1;
}

int poll(struct pollfd *fds, nfds_t nfds, int timeout_ms) {
    u64 start = osGetTime();
    for (;;) {
        int count = 0;
        for (nfds_t i = 0; i < nfds; i++) {
            fds[i].revents = 0;
            if (fds[i].fd < 0) continue;
            int sock = fd_to_sock(fds[i].fd);
            if (sock < 0) {
                fds[i].revents = fds[i].events & (POLLIN | POLLOUT);   /* files are always ready */
            } else {
                if ((fds[i].events & (POLLIN | POLLPRI)) && sock_ready(sock, false)) fds[i].revents |= POLLIN;
                if ((fds[i].events & POLLOUT) && sock_ready(sock, true)) fds[i].revents |= POLLOUT;
            }
            if (fds[i].revents) count++;
        }
        if (count > 0) return count;
        if (!wait_step(start, timeout_ms)) return 0;
    }
}

int __wrap_select(int n, fd_set *rd, fd_set *wr, fd_set *ex, struct timeval *tv) {
    int timeout_ms = tv ? (int)(tv->tv_sec * 1000 + tv->tv_usec / 1000) : -1;
    fd_set in_rd, in_wr;
    FD_ZERO(&in_rd);
    FD_ZERO(&in_wr);
    if (rd) in_rd = *rd;
    if (wr) in_wr = *wr;
    if (n > CGLUE_FD_MAX) n = CGLUE_FD_MAX;
    u64 start = osGetTime();
    for (;;) {
        int count = 0;
        if (rd) FD_ZERO(rd);
        if (wr) FD_ZERO(wr);
        if (ex) FD_ZERO(ex);
        for (int fd = 0; fd < n; fd++) {
            bool want_r = rd && FD_ISSET(fd, &in_rd), want_w = wr && FD_ISSET(fd, &in_wr);
            if (!want_r && !want_w) continue;
            int sock = fd_to_sock(fd);
            bool r_ok = want_r && (sock < 0 || sock_ready(sock, false));
            bool w_ok = want_w && (sock < 0 || sock_ready(sock, true));
            if (r_ok) { FD_SET(fd, rd); count++; }
            if (w_ok) { FD_SET(fd, wr); count++; }
        }
        if (count > 0) return count;
        if (!wait_step(start, timeout_ms)) return 0;
    }
}

/* ---- sdmc:/ and romfs:/ paths -------------------------------------------- */

static char g_romfs_root[192] = "ms0:/PSP/GAME/3dsmaps/romfs/";
/* Device the EBOOT ran from: "ms0:" (Memory Stick) or "ef0:" (PSP Go internal
 * storage). sdmc:/ data goes to the same device, so a Go without an M2 card works. */
static char g_sd_dev[8] = "ms0:";

void ctru_shim_set_app_dir(const char *eboot_path) {
    if (!eboot_path) return;
    const char *colon = strchr(eboot_path, ':');
    if (colon && colon - eboot_path >= 2 && colon - eboot_path <= 4) {
        size_t d = (size_t)(colon - eboot_path) + 1;
        memcpy(g_sd_dev, eboot_path, d);
        g_sd_dev[d] = 0;
    }
    const char *slash = strrchr(eboot_path, '/');
    if (!slash) return;
    size_t n = (size_t)(slash - eboot_path) + 1;
    if (n + 7 > sizeof(g_romfs_root)) return;
    memcpy(g_romfs_root, eboot_path, n);
    strcpy(g_romfs_root + n, "romfs/");
}

/* Storage paths of the shared code, on the device the app runs from:
 *   sdmc:/3ds_google_maps_debug.log, ms0:/3ds_google_maps_debug.log -> <dev>/GoNavi/debug.log
 *   sdmc:/3ds_google_maps/...                                       -> <dev>/GoNavi/...
 *   sdmc:/..., ms0:/...                                             -> <dev>/...
 * The ms0:/ case matters on a PSP Go with no card: the shared logger writes to
 * PLAT_SD_ROOT, which is ms0:/ on the PSP, and that log used to go nowhere. */
const char *ctru_path(const char *in, char *buf, size_t size) {
    if (!in) return in;
    const char *rest = NULL;
    if (strncmp(in, "sdmc:/", 6) == 0) rest = in + 6;
    else if (strncmp(in, "ms0:/", 5) == 0 && strcmp(g_sd_dev, "ms0:") != 0) rest = in + 5;
    else if (strncmp(in, "ms0:/" APP_OLD_DATA_DIR, 5 + sizeof(APP_OLD_DATA_DIR) - 1) == 0) rest = in + 5;
    if (rest) {
        static const char old[] = APP_OLD_DATA_DIR;
        const size_t on = sizeof old - 1;
        if (strcmp(rest, APP_OLD_DATA_DIR "_debug.log") == 0)
            snprintf(buf, size, "%s/" APP_DATA_DIR "/debug.log", g_sd_dev);
        else if (strncmp(rest, old, on) == 0 && (rest[on] == '/' || rest[on] == 0))
            snprintf(buf, size, "%s/" APP_DATA_DIR "%s", g_sd_dev, rest + on);
        else
            snprintf(buf, size, "%s/%s", g_sd_dev, rest);
        return buf;
    }
    if (strncmp(in, "romfs:/", 7) == 0) {
        snprintf(buf, size, "%s%s", g_romfs_root, in + 7);
        return buf;
    }
    return in;
}

FILE *__real_fopen(const char *path, const char *mode);
int __real_stat(const char *path, struct stat *st);
int __real_mkdir(const char *path, mode_t mode);
DIR *__real_opendir(const char *path);
int __real_remove(const char *path);
int __real_rename(const char *a, const char *b);
int __real_unlink(const char *path);

FILE *__wrap_fopen(const char *path, const char *mode) {
    char b[256];
    return __real_fopen(ctru_path(path, b, sizeof b), mode);
}

int __wrap_stat(const char *path, struct stat *st) {
    char b[256];
    return __real_stat(ctru_path(path, b, sizeof b), st);
}

int __wrap_mkdir(const char *path, mode_t mode) {
    char b[256];
    return __real_mkdir(ctru_path(path, b, sizeof b), mode);
}

DIR *__wrap_opendir(const char *path) {
    char b[256];
    return __real_opendir(ctru_path(path, b, sizeof b));
}

int __wrap_remove(const char *path) {
    char b[256];
    return __real_remove(ctru_path(path, b, sizeof b));
}

int __wrap_rename(const char *a, const char *bb) {
    char b1[256], b2[256];
    return __real_rename(ctru_path(a, b1, sizeof b1), ctru_path(bb, b2, sizeof b2));
}

const char *ctru_shim_migrate_data(void) {
    char oldp[64], newp[64], oldlog[80];
    struct stat st;
    snprintf(oldp, sizeof oldp, "%s/" APP_OLD_DATA_DIR, g_sd_dev);
    snprintf(newp, sizeof newp, "%s/" APP_DATA_DIR, g_sd_dev);
    if (__real_stat(newp, &st) == 0) return "kept";
    if (__real_stat(oldp, &st) != 0) return "new";
    if (__real_rename(oldp, newp) != 0) return "rename failed";
    snprintf(oldlog, sizeof oldlog, "%s/" APP_OLD_DATA_DIR "_debug.log", g_sd_dev);
    __real_unlink(oldlog);   /* the old build's log, now written inside the folder */
    return "moved";
}

int __wrap_unlink(const char *path) {
    char b[256];
    return __real_unlink(ctru_path(path, b, sizeof b));
}

/* ---- local time ---------------------------------------------------------- */

void ctru_shim_init_timezone(void) {
    int tz = 0, dst = 0;
    if (sceUtilityGetSystemParamInt(PSP_SYSTEMPARAM_ID_INT_TIMEZONE, &tz) < 0) tz = 0;
    if (sceUtilityGetSystemParamInt(PSP_SYSTEMPARAM_ID_INT_DAYLIGHTSAVINGS, &dst) < 0) dst = 0;
    int minutes = tz + (dst ? 60 : 0);   /* east of UTC */
    int a = minutes < 0 ? -minutes : minutes;
    char buf[32];
    /* POSIX TZ counts west as positive */
    snprintf(buf, sizeof buf, "LOC%c%d:%02d", minutes > 0 ? '-' : '+', a / 60, a % 60);
    setenv("TZ", buf, 1);
    tzset();
}

/* ---- SOCU network info --------------------------------------------------- */

static uint32_t apctl_addr(int code) {
    union SceNetApctlInfo info;
    memset(&info, 0, sizeof(info));
    if (sceNetApctlGetInfo(code, &info) < 0) return 0;
    return inet_addr(info.ip);   /* the ip, gateway and mask fields share the union's start */
}

int SOCU_GetNetworkOpt(int level, int optname, void *optval, socklen_t *optlen) {
    if (level != SOL_CONFIG || optname != NETOPT_ROUTING_TABLE || !optval || !optlen) return -1;
    if (*optlen < sizeof(SOCU_RoutingTableEntry)) return -1;
    SOCU_RoutingTableEntry *e = (SOCU_RoutingTableEntry *)optval;
    memset(e, 0, sizeof(*e));
    e->gateway.s_addr = apctl_addr(PSP_NET_APCTL_INFO_GATEWAY);
    e->flags = e->gateway.s_addr ? ROUTING_FLAG_G : 0;
    *optlen = sizeof(*e);
    return e->gateway.s_addr ? 0 : -1;
}

int SOCU_GetIPInfo(struct in_addr *ip, struct in_addr *netmask, struct in_addr *broadcast) {
    uint32_t a = apctl_addr(PSP_NET_APCTL_INFO_IP);
    uint32_t m = apctl_addr(PSP_NET_APCTL_INFO_SUBNETMASK);
    if (!a) return -1;
    if (!m) m = inet_addr("255.255.255.0");
    if (ip) ip->s_addr = a;
    if (netmask) netmask->s_addr = m;
    if (broadcast) broadcast->s_addr = (a & m) | ~m;
    return 0;
}

int __real_rmdir(const char *path);
int __wrap_rmdir(const char *path) {
    char b[256];
    return __real_rmdir(ctru_path(path, b, sizeof b));
}

/* libcglue's accept() sets errno to ENOENT on every failure, so "no client yet"
 * on a non-blocking socket (EAGAIN) looked fatal and the HTTPS GPS server thread
 * quit at once. This one reports the stack's own errno and registers the new
 * socket the way cglue's socket() does. */
extern int __fdman_get_new_descriptor(void);

int __wrap_accept(int fd, struct sockaddr *addr, socklen_t *len) {
    int sock = fd_to_sock(fd);
    if (sock < 0) { errno = EBADF; return -1; }
    int r = sceNetInetAccept(sock, addr, len);
    if (r < 0) {
        errno = sceNetInetGetErrno();
        return -1;
    }
    int nfd = __fdman_get_new_descriptor();
    if (nfd < 0) {
        sceNetInetClose(r);
        errno = EMFILE;
        return -1;
    }
    uint8_t *d = (uint8_t *)__descriptormap[nfd];
    *(uint32_t *)d = (uint32_t)r;
    d[16] = CGLUE_TYPE_SOCKET;
    return nfd;
}
