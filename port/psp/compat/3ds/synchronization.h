/*
 * 3ds/synchronization.h  --  PSP stand-in for libctru's LightLock and LightEvent.
 * Both are kernel semaphores, made on Init (or on first use if a static one was
 * never initialised). See port/psp/ctru_shim.c.
 */
#ifndef PSP_COMPAT_3DS_SYNC_H
#define PSP_COMPAT_3DS_SYNC_H

#include <stdint.h>

typedef struct {
    volatile int32_t sema;   /* SceUID, 0 until created */
} LightLock;

typedef enum {
    RESET_ONESHOT = 0,
    RESET_STICKY  = 1,
    RESET_PULSE   = 2,
} ResetType;

typedef struct {
    volatile int32_t sema;
    int32_t reset_type;
    volatile int32_t state;
} LightEvent;

void LightLock_Init(LightLock *lock);
void LightLock_Lock(LightLock *lock);
int  LightLock_TryLock(LightLock *lock);   /* 0 on success, as libctru */
void LightLock_Unlock(LightLock *lock);

void LightEvent_Init(LightEvent *event, ResetType reset_type);
void LightEvent_Clear(LightEvent *event);
void LightEvent_Signal(LightEvent *event);
void LightEvent_Wait(LightEvent *event);
int  LightEvent_TryWait(LightEvent *event);

#endif /* PSP_COMPAT_3DS_SYNC_H */
