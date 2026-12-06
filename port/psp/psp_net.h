/*
 * psp_net.h  --  Wi-Fi and system dialogs for the PSP port.
 *
 * The network stack is loaded once at start. Connecting uses one of the PSP's
 * saved network settings: either straight away by number (no dialog, the default
 * is the first saved connection) or through the system "Network Settings" dialog,
 * where the owner picks one. The on-screen keyboard is the system one too.
 */
#ifndef PSP_NET_H
#define PSP_NET_H

#include <stdbool.h>
#include <stddef.h>

typedef enum {
    PSPNET_OFF = 0,        /* stack not loaded */
    PSPNET_IDLE,           /* loaded, not connected */
    PSPNET_CONNECTING,
    PSPNET_CONNECTED,
    PSPNET_FAILED
} PspNetState;

bool psp_net_init(void);
void psp_net_shutdown(void);

/* Starts connecting to saved connection number profile (1-based) without a dialog. */
void psp_net_connect(int profile);
void psp_net_disconnect(void);
/* Call every frame: follows the connection state. */
PspNetState psp_net_poll(void);
const char *psp_net_status_text(void);
/* Own IPv4 address as text, "" when not connected. */
const char *psp_net_ip(void);
/* Wi-Fi switch on the side of the PSP (the PSP Go has one too). */
bool psp_net_switch_on(void);
#ifdef EMU_TEST
/* Test scripts only: drop the link the way a failing hotspot does. */
void psp_net_test_drop(void);
#endif

/* A frame drawer the dialogs use for their background. */
typedef void (*PspDrawBg)(void);

/* System "Network Settings" connect dialog. True when it ended connected. */
bool psp_net_dialog(PspDrawBg draw_bg);

/* System keyboard. Returns true and fills out (UTF-8) when the owner confirmed. */
bool psp_osk(const char *title, const char *initial, char *out, size_t out_size, PspDrawBg draw_bg);

#endif /* PSP_NET_H */
