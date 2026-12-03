/*
 * platform_psp.c  --  Console hooks for the PSP (pspsdk).
 *
 * Time is the kernel's microsecond system clock since boot, in milliseconds: the
 * same clock as the libctru shim's osGetTime() (port/psp/ctru_shim.c), so times
 * from the shared modules and the port can be compared.
 */

#include "platform.h"
#include <pspkernel.h>

uint64_t plat_time_ms(void) {
    return (uint64_t)sceKernelGetSystemTimeWide() / 1000u;
}

void plat_sleep_ms(uint32_t ms) {
    sceKernelDelayThread((SceUInt)ms * 1000u);
}
