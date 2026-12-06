/*
 * entropy.c - random bytes for Mbed TLS on the PSP.
 *
 * Mbed TLS asks the C library's getentropy() for its seed. pspdev's version
 * (libcglue) is a Mersenne Twister seeded with time(), so every TLS key, and the
 * phone link's own key, could be guessed from roughly when it was made. The PSP
 * has no hardware random source that a user-mode program can reach, so this one
 * gathers timing jitter instead: the microsecond clock read around many short
 * thread sleeps, whose wake-up times move with interrupts (Wi-Fi, display, audio).
 * Those readings, the RTC and the analog stick are hashed into a pool with
 * SHA-256, and output is hashed from the pool and a counter.
 *
 * Defining _getentropy here replaces libcglue's, because the linker only takes an
 * archive member for symbols that are still undefined.
 */
#include <pspkernel.h>
#include <pspthreadman.h>
#include <psprtc.h>
#include <pspctrl.h>
#include <pthread.h>
#include <string.h>
#include <stdint.h>
#include <stddef.h>
#include <mbedtls/sha256.h>
#include <mbedtls/platform_util.h>

#define JITTER_SAMPLES 96

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static unsigned char   g_pool[32];
static uint64_t        g_counter;

static void stir(void)
{
    struct {
        uint64_t sys_time;
        uint64_t rtc_tick;
        SceCtrlData pad;
        uint32_t jitter[JITTER_SAMPLES];
    } s;
    memset(&s, 0, sizeof s);

    s.sys_time = sceKernelGetSystemTimeWide();
    sceRtcGetCurrentTick(&s.rtc_tick);
    sceCtrlPeekBufferPositive(&s.pad, 1);
    for (int i = 0; i < JITTER_SAMPLES; i++) {
        uint32_t t0 = sceKernelGetSystemTimeLow();
        sceKernelDelayThread(20 + (i & 7) * 5);
        s.jitter[i] = sceKernelGetSystemTimeLow() - t0;
    }

    mbedtls_sha256_context h;
    mbedtls_sha256_init(&h);
    mbedtls_sha256_starts_ret(&h, 0);
    mbedtls_sha256_update_ret(&h, g_pool, sizeof g_pool);
    mbedtls_sha256_update_ret(&h, (const unsigned char *)&s, sizeof s);
    mbedtls_sha256_finish_ret(&h, g_pool);
    mbedtls_sha256_free(&h);
    mbedtls_platform_zeroize(&s, sizeof s);
}

int _getentropy(void *buf, size_t len)
{
    unsigned char *out = buf;
    pthread_mutex_lock(&g_lock);
    stir();
    while (len > 0) {
        unsigned char block[32];
        mbedtls_sha256_context h;
        mbedtls_sha256_init(&h);
        mbedtls_sha256_starts_ret(&h, 0);
        mbedtls_sha256_update_ret(&h, g_pool, sizeof g_pool);
        mbedtls_sha256_update_ret(&h, (const unsigned char *)&g_counter, sizeof g_counter);
        mbedtls_sha256_finish_ret(&h, block);
        mbedtls_sha256_free(&h);
        g_counter++;
        size_t n = len < sizeof block ? len : sizeof block;
        memcpy(out, block, n);
        mbedtls_platform_zeroize(block, sizeof block);
        out += n;
        len -= n;
    }
    pthread_mutex_unlock(&g_lock);
    return 0;
}
