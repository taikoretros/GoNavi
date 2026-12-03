/*
 * 3ds.h  --  PSP stand-in for the parts of libctru the shared modules use.
 *
 * The 3DS modules (network, nav, gps, gps_nmea, gps_server, tilepack, alerts_ui,
 * voice, beep) include <3ds.h> for integer types, threads, LightLock/LightEvent,
 * the clock, and the SOC/AC/csnd services. This header gives them PSP versions
 * (port/psp/ctru_shim.c) so they compile unchanged. It is on the include path only
 * for the PSP build.
 */
#ifndef PSP_COMPAT_3DS_H
#define PSP_COMPAT_3DS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdlib.h>
#include <malloc.h>
#include <sys/socket.h>
#include <netinet/in.h>

typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t   s8;
typedef int16_t  s16;
typedef int32_t  s32;
typedef int64_t  s64;
typedef volatile u8  vu8;
typedef volatile u16 vu16;
typedef volatile u32 vu32;
typedef volatile u64 vu64;
typedef volatile s32 vs32;
typedef s32 Result;

#define U64_MAX UINT64_MAX
#define U32_MAX UINT32_MAX
#define S64_MAX INT64_MAX

#define R_SUCCEEDED(res) ((res) >= 0)
#define R_FAILED(res)    ((res) < 0)
#ifndef BIT
#define BIT(n) (1U << (n))
#endif

#include "3ds/synchronization.h"

/* ---- time ---------------------------------------------------------------- */
u64  osGetTime(void);                 /* milliseconds, monotonic */
void svcSleepThread(s64 ns);

/* ---- threads ------------------------------------------------------------- */
typedef struct CtruThread *Thread;
typedef void (*ThreadFunc)(void *);
/* prio uses the 3DS scale (0x18 high .. 0x3F low, main thread 0x30); it is mapped
 * onto PSP priorities around the main thread's. core_id is ignored. */
Thread threadCreate(ThreadFunc entry, void *arg, size_t stack_size, int prio, int core_id, bool detached);
Result threadJoin(Thread thread, u64 timeout_ns);
void   threadFree(Thread thread);
void   threadDetach(Thread thread);

/* ---- network services ---------------------------------------------------- */
Result socInit(u32 *context_addr, u32 context_size);   /* no-op, the PSP brings the stack up in psp_net.c */
Result socExit(void);
Result acInit(void);
void   acExit(void);
Result ACU_GetWifiStatus(u32 *out);                     /* 1 while the access point is connected */
long   gethostid(void);                                 /* own IPv4, network byte order */

/* SOCU network info, answered from the PSP access point state. */
typedef struct {
    struct in_addr dest_ip;
    struct in_addr netmask;
    struct in_addr gateway;
    u32 flags;
    u64 time;
} SOCU_RoutingTableEntry;
#define SOL_CONFIG           0xfffe
#define NETOPT_ROUTING_TABLE 0x4006
#define ROUTING_FLAG_G       0x01
int SOCU_GetNetworkOpt(int level, int optname, void *optval, socklen_t *optlen);
int SOCU_GetIPInfo(struct in_addr *ip, struct in_addr *netmask, struct in_addr *broadcast);

/* httpc: the 3DS system HTTP service. network.c only reaches it when curl failed to
 * start; on the PSP curl always starts, so these just fail. */
typedef struct { u32 servhandle; u32 httphandle; } httpcContext;
typedef enum { HTTPC_METHOD_GET = 1 } HTTPC_RequestMethod;
#define SSLCOPT_DisableVerify 0x200
#define HTTPC_RESULTCODE_DOWNLOADPENDING 0xd840a02b
static inline Result httpcOpenContext(httpcContext *c, int m, const char *u, int p) { (void)c; (void)m; (void)u; (void)p; return -1; }
static inline Result httpcSetSSLOpt(httpcContext *c, u32 o) { (void)c; (void)o; return -1; }
static inline Result httpcAddRequestHeaderField(httpcContext *c, const char *n, const char *v) { (void)c; (void)n; (void)v; return -1; }
static inline Result httpcCloseContext(httpcContext *c) { (void)c; return 0; }
static inline Result httpcBeginRequest(httpcContext *c) { (void)c; return -1; }
static inline Result httpcGetResponseStatusCode(httpcContext *c, u32 *s) { (void)c; *s = 0; return -1; }
static inline Result httpcGetResponseHeader(httpcContext *c, const char *n, char *v, u32 s) { (void)c; (void)n; if (s) v[0] = 0; return -1; }
static inline Result httpcGetDownloadSizeState(httpcContext *c, u32 *d, u32 *t) { (void)c; if (d) *d = 0; if (t) *t = 0; return -1; }
static inline Result httpcDownloadData(httpcContext *c, u8 *b, u32 s, u32 *r) { (void)c; (void)b; (void)s; *r = 0; return -1; }

/* ---- memory -------------------------------------------------------------- */
void *linearAlloc(size_t size);
void  linearFree(void *mem);
Result GSPGPU_FlushDataCache(const void *adr, u32 size);

/* ---- csnd (played by the PSP mixer in ctru_shim.c) ------------------------ */
#define SOUND_FORMAT_8BIT   (0u << 12)
#define SOUND_FORMAT_16BIT  (1u << 12)
#define SOUND_ONE_SHOT      (0u << 10)
#define SOUND_REPEAT        (1u << 10)
Result csndInit(void);
void   csndExit(void);
Result csndPlaySound(int chn, u32 flags, u32 sampleRate, float vol, float pan, void *data0, void *data1, u32 size);
void   CSND_SetPlayState(u32 channel, u32 value);
void   CSND_SetVol(u32 channel, u32 chnVolumes, u32 capVolumes);
Result csndExecCmds(bool waitDone);

/* ---- ndsp: never available, beep.c falls back to csnd --------------------- */
typedef struct {
    void *data_vaddr;
    u32 nsamples;
    int status;
} ndspWaveBuf;
#define NDSP_OUTPUT_STEREO     1
#define NDSP_INTERP_NONE       0
#define NDSP_FORMAT_MONO_PCM16 5
static inline Result ndspInit(void) { return -1; }
static inline void ndspExit(void) {}
static inline void ndspSetOutputMode(int m) { (void)m; }
static inline void ndspChnReset(int c) { (void)c; }
static inline void ndspChnSetInterp(int c, int i) { (void)c; (void)i; }
static inline void ndspChnSetRate(int c, float r) { (void)c; (void)r; }
static inline void ndspChnSetFormat(int c, int f) { (void)c; (void)f; }
static inline void ndspChnSetMix(int c, float *m) { (void)c; (void)m; }
static inline void ndspChnWaveBufClear(int c) { (void)c; }
static inline void ndspChnWaveBufAdd(int c, ndspWaveBuf *b) { (void)c; (void)b; }

#endif /* PSP_COMPAT_3DS_H */
