/*
 * psp_net.c  --  Wi-Fi and system dialogs for the PSP port. See psp_net.h.
 */
#include "psp_net.h"
#include "gfx.h"
#include "logging.h"

#include <pspkernel.h>
#include <pspdisplay.h>
#include <pspgu.h>
#include <psputility.h>
#include <pspnet.h>
#include <pspnet_inet.h>
#include <pspnet_apctl.h>
#include <pspnet_resolver.h>
#include <pspwlan.h>
#include <stdio.h>
#include <string.h>

static PspNetState g_state = PSPNET_OFF;
static int g_last_apctl = -1;
static char g_status[64] = "Wi-Fi off";
static char g_ip[20] = "";

/* One connection attempt: which saved connection, when it started, how far it got
 * and what the firmware reported. The apctl handler runs on the network thread,
 * so it only sets these flags; psp_net_poll() acts on them. */
#define CONNECT_TIMEOUT_MS  40000u
#define NEVER_STARTED_MS     6000u
#define RETRY_DELAY_MS      10000u
#define MAX_AUTO_RETRIES        5
static int g_profile = 1;
static u64 g_connect_ms = 0;
static u64 g_fail_ms = 0;
static int g_retries = 0;
static int g_stage = 0;               /* furthest step reached, see stage_of() */
static volatile int g_ev_error = 0;   /* the firmware reported an error event */
static volatile int g_ev_code = 0;
static volatile int g_ev_state = 0;   /* highest-ranked state the handler saw */

static u64 now_ms(void) { return (u64)sceKernelGetSystemTimeWide() / 1000u; }

/* apctl states are not numbered in connection order: scan 1, join 2, EAP 5,
 * key exchange 6, then getting an IP 3. Rank them so "how far" can be compared. */
static int stage_of(int st) {
    switch (st) {
        case PSP_NET_APCTL_STATE_SCANNING: return 1;
        case PSP_NET_APCTL_STATE_JOINING: return 2;
        case PSP_NET_APCTL_STATE_EAP_AUTH:
        case PSP_NET_APCTL_STATE_KEY_EXCHANGE: return 3;
        case PSP_NET_APCTL_STATE_GETTING_IP: return 4;
        case PSP_NET_APCTL_STATE_GOT_IP: return 5;
        default: return 0;
    }
}

static void apctl_handler(int old_state, int new_state, int event, int error, void *arg) {
    (void)old_state; (void)arg;
    if (stage_of(new_state) > g_ev_state) g_ev_state = stage_of(new_state);
    if (event == PSP_NET_APCTL_EVENT_ERROR) { g_ev_code = error; g_ev_error = 1; }
}

static void connect_failed(const char *why) {
    int code = g_ev_error ? g_ev_code : 0;
    const char *msg;
    if (why) msg = why;
    else if (g_stage <= 1) msg = "Hotspot not found (2.4 GHz on?)";
    else if (g_stage <= 3) msg = "Hotspot refused PSP (password, WPA2?)";
    else msg = "Joined, but got no IP address";
    log_write("[PSPNET] connect failed: %s, stage %d, error %08x, after %u ms\n",
              msg, g_stage, (unsigned)code, (unsigned)(now_ms() - g_connect_ms));
    g_state = PSPNET_FAILED;
    g_fail_ms = now_ms();
    g_ip[0] = 0;
    snprintf(g_status, sizeof g_status, "%s", msg);
}

static void start_connect(void) {
    int st = 0;
    if (sceNetApctlGetState(&st) >= 0 && st != PSP_NET_APCTL_STATE_DISCONNECTED) {
        sceNetApctlDisconnect();
        for (int i = 0; i < 100; i++) {          /* up to 1 s for the old link to drop */
            if (sceNetApctlGetState(&st) < 0 || st == PSP_NET_APCTL_STATE_DISCONNECTED) break;
            sceKernelDelayThread(10 * 1000);
        }
    }
    g_ev_error = 0;
    g_ev_code = 0;
    g_ev_state = 0;
    g_stage = 0;
    g_last_apctl = -1;
    g_connect_ms = now_ms();
    int r = sceNetApctlConnect(g_profile);
    log_write("[PSPNET] connect profile %d (try %d): %08x\n", g_profile, g_retries + 1, (unsigned)r);
    if (r < 0) {
        g_state = PSPNET_FAILED;
        g_fail_ms = now_ms();
        snprintf(g_status, sizeof g_status, "Can't use saved connection %d", g_profile);
        return;
    }
    g_state = PSPNET_CONNECTING;
    snprintf(g_status, sizeof g_status, "Connecting...");
}

bool psp_net_init(void) {
    if (g_state != PSPNET_OFF) return true;
    int r;
    if ((r = sceUtilityLoadNetModule(PSP_NET_MODULE_COMMON)) < 0) log_write("[PSPNET] load common: %08x\n", r);
    if ((r = sceUtilityLoadNetModule(PSP_NET_MODULE_INET)) < 0) log_write("[PSPNET] load inet: %08x\n", r);
    if ((r = sceNetInit(128 * 1024, 42, 4 * 1024, 42, 4 * 1024)) < 0) {
        log_write("[PSPNET] sceNetInit: %08x\n", r);
        snprintf(g_status, sizeof g_status, "Network stack failed");
        return false;
    }
    if ((r = sceNetInetInit()) < 0) log_write("[PSPNET] sceNetInetInit: %08x\n", r);
    if ((r = sceNetResolverInit()) < 0) log_write("[PSPNET] sceNetResolverInit: %08x\n", r);
    if ((r = sceNetApctlInit(0x8000, 48)) < 0) log_write("[PSPNET] sceNetApctlInit: %08x\n", r);
    if ((r = sceNetApctlAddHandler(apctl_handler, NULL)) < 0) log_write("[PSPNET] add handler: %08x\n", r);
    g_state = PSPNET_IDLE;
    snprintf(g_status, sizeof g_status, "Wi-Fi not connected");
    log_write("[PSPNET] stack up\n");
    return true;
}

void psp_net_shutdown(void) {
    if (g_state == PSPNET_OFF) return;
    sceNetApctlDisconnect();
    sceNetApctlTerm();
    sceNetResolverTerm();
    sceNetInetTerm();
    sceNetTerm();
    sceUtilityUnloadNetModule(PSP_NET_MODULE_INET);
    sceUtilityUnloadNetModule(PSP_NET_MODULE_COMMON);
    g_state = PSPNET_OFF;
}

bool psp_net_switch_on(void) {
    return sceWlanGetSwitchState() != 0;
}

/* A request from the owner (or the app's start): always allowed unless already
 * connected or an attempt started moments ago, and it resets the retry count. */
void psp_net_connect(int profile) {
    if (g_state == PSPNET_OFF && !psp_net_init()) return;
    if (g_state == PSPNET_CONNECTED) return;
    if (g_state == PSPNET_CONNECTING && now_ms() - g_connect_ms < 3000u) return;
    if (!psp_net_switch_on()) {
        g_state = PSPNET_FAILED;
        g_fail_ms = now_ms();
        g_retries = MAX_AUTO_RETRIES;    /* nothing to retry until the switch is on */
        snprintf(g_status, sizeof g_status, "Wi-Fi switch is off");
        return;
    }
    g_profile = profile < 1 ? 1 : profile;
    g_retries = 0;
    start_connect();
}

void psp_net_disconnect(void) {
    if (g_state == PSPNET_OFF) return;
    sceNetApctlDisconnect();
    g_state = PSPNET_IDLE;
    g_ip[0] = 0;
    snprintf(g_status, sizeof g_status, "Wi-Fi not connected");
}

static const char *stage_text(int st) {
    switch (st) {
        case PSP_NET_APCTL_STATE_SCANNING: return "looking for hotspot";
        case PSP_NET_APCTL_STATE_JOINING: return "joining";
        case PSP_NET_APCTL_STATE_EAP_AUTH:
        case PSP_NET_APCTL_STATE_KEY_EXCHANGE: return "checking password";
        case PSP_NET_APCTL_STATE_GETTING_IP: return "getting address";
        default: return "starting";
    }
}

PspNetState psp_net_poll(void) {
    if (g_state == PSPNET_OFF) return g_state;
    int st = 0;
    if (sceNetApctlGetState(&st) < 0) return g_state;
    if (st != g_last_apctl) {
        log_write("[PSPNET] apctl state %d\n", st);
        g_last_apctl = st;
    }
    if (stage_of(st) > g_stage) g_stage = stage_of(st);
    if (g_ev_state > g_stage) g_stage = g_ev_state;
    u64 now = now_ms();

    if (st == PSP_NET_APCTL_STATE_GOT_IP) {
        if (g_state != PSPNET_CONNECTED) {
            union SceNetApctlInfo info;
            memset(&info, 0, sizeof info);
            if (sceNetApctlGetInfo(PSP_NET_APCTL_INFO_IP, &info) == 0) {
                snprintf(g_ip, sizeof g_ip, "%s", info.ip);
            }
            union SceNetApctlInfo ssid;
            memset(&ssid, 0, sizeof ssid);
            sceNetApctlGetInfo(PSP_NET_APCTL_INFO_SSID, &ssid);
            snprintf(g_status, sizeof g_status, "Wi-Fi %s", ((const char *)ssid.ssid)[0] ? (const char *)ssid.ssid : g_ip);
            log_write("[PSPNET] connected, ip %s, after %u ms\n", g_ip, (unsigned)(now - g_connect_ms));
        }
        g_state = PSPNET_CONNECTED;
        g_retries = 0;
    } else if (g_state == PSPNET_CONNECTED) {
        /* The link dropped (hotspot gone, out of range): try to get it back. */
        log_write("[PSPNET] link lost (state %d)\n", st);
        g_state = PSPNET_FAILED;
        g_fail_ms = now;
        g_retries = 0;
        g_ip[0] = 0;
        snprintf(g_status, sizeof g_status, "Wi-Fi lost, reconnecting...");
    } else if (g_state == PSPNET_CONNECTING) {
        u64 el = now - g_connect_ms;
        if (g_ev_error) connect_failed(NULL);
        else if (st == PSP_NET_APCTL_STATE_DISCONNECTED && g_stage > 0) connect_failed(NULL);
        else if (st == PSP_NET_APCTL_STATE_DISCONNECTED && el > NEVER_STARTED_MS) connect_failed("Wi-Fi didn't start");
        else if (el > CONNECT_TIMEOUT_MS) connect_failed("Wi-Fi timed out");
        else snprintf(g_status, sizeof g_status, "Connecting: %s...", stage_text(st));
    } else if (g_state == PSPNET_FAILED && g_retries < MAX_AUTO_RETRIES &&
               now - g_fail_ms > RETRY_DELAY_MS && psp_net_switch_on()) {
        g_retries++;
        start_connect();
    }
    return g_state;
}

#ifdef EMU_TEST
void psp_net_test_drop(void) {
    log_write("[PSPNET] test: dropping the link\n");
    sceNetApctlDisconnect();
}
#endif

const char *psp_net_status_text(void) { return g_status; }
const char *psp_net_ip(void) { return g_ip; }

/* ---- system dialogs ------------------------------------------------------ */

static void fill_common(pspUtilityDialogCommon *c, size_t size) {
    memset(c, 0, size);
    c->size = (unsigned int)size;
    sceUtilityGetSystemParamInt(PSP_SYSTEMPARAM_ID_INT_LANGUAGE, &c->language);
    sceUtilityGetSystemParamInt(PSP_SYSTEMPARAM_ID_INT_UNKNOWN, &c->buttonSwap);
    c->graphicsThread = 17;
    c->accessThread = 19;
    c->fontThread = 18;
    c->soundThread = 16;
}

static void netconf_update(void) { sceUtilityNetconfUpdate(1); }
static void osk_update(void) { sceUtilityOskUpdate(1); }

bool psp_net_dialog(PspDrawBg draw_bg) {
    if (g_state == PSPNET_OFF && !psp_net_init()) return false;
    pspUtilityNetconfData data;
    fill_common(&data.base, sizeof(data));
    data.action = PSP_NETCONF_ACTION_CONNECTAP;
    struct pspUtilityNetconfAdhoc adhoc;
    memset(&adhoc, 0, sizeof adhoc);
    data.adhocparam = &adhoc;
    if (sceUtilityNetconfInitStart(&data) < 0) return false;
    for (;;) {
        int status = sceUtilityNetconfGetStatus();
        if (status == PSP_UTILITY_DIALOG_NONE) break;
        gfx_frame_begin(GFX_RGBA(0, 0, 0, 255));
        if (draw_bg) draw_bg();
        if (status == PSP_UTILITY_DIALOG_VISIBLE) {
            gfx_frame_end_hook(true, netconf_update);
        } else {
            if (status == PSP_UTILITY_DIALOG_QUIT) sceUtilityNetconfShutdownStart();
            gfx_frame_end(true);
        }
    }
    /* The dialog connects (or not) by itself. Pick up its result, and keep the
     * profile it used out of the auto-retry, which only knows numbered profiles. */
    int st = 0;
    sceNetApctlGetState(&st);
    log_write("[PSPNET] dialog closed, apctl state %d\n", st);
    g_retries = MAX_AUTO_RETRIES;
    if (st == PSP_NET_APCTL_STATE_GOT_IP) {
        g_state = PSPNET_CONNECTING;
        g_connect_ms = now_ms();
    } else {
        g_state = PSPNET_IDLE;
        snprintf(g_status, sizeof g_status, "Wi-Fi not connected");
    }
    return psp_net_poll() == PSPNET_CONNECTED;
}

static void utf8_to_utf16(const char *in, unsigned short *out, size_t max) {
    size_t n = 0;
    const unsigned char *s = (const unsigned char *)(in ? in : "");
    while (*s && n + 1 < max) {
        unsigned int c = *s;
        if (c < 0x80) { s += 1; }
        else if ((c & 0xE0) == 0xC0 && s[1]) { c = ((c & 0x1F) << 6) | (s[1] & 0x3F); s += 2; }
        else if ((c & 0xF0) == 0xE0 && s[1] && s[2]) { c = ((c & 0x0F) << 12) | ((s[1] & 0x3F) << 6) | (s[2] & 0x3F); s += 3; }
        else { c = '?'; s += 1; }
        out[n++] = (unsigned short)c;
    }
    out[n] = 0;
}

static void utf16_to_utf8(const unsigned short *in, char *out, size_t max) {
    size_t n = 0;
    for (; *in && n + 4 < max; in++) {
        unsigned int c = *in;
        if (c < 0x80) out[n++] = (char)c;
        else if (c < 0x800) { out[n++] = (char)(0xC0 | (c >> 6)); out[n++] = (char)(0x80 | (c & 0x3F)); }
        else { out[n++] = (char)(0xE0 | (c >> 12)); out[n++] = (char)(0x80 | ((c >> 6) & 0x3F)); out[n++] = (char)(0x80 | (c & 0x3F)); }
    }
    out[n] = 0;
}

bool psp_osk(const char *title, const char *initial, char *out, size_t out_size, PspDrawBg draw_bg) {
    static unsigned short desc[64], intext[256], outtext[256];
    utf8_to_utf16(title, desc, 64);
    utf8_to_utf16(initial, intext, 256);
    memset(outtext, 0, sizeof outtext);

    SceUtilityOskData data;
    memset(&data, 0, sizeof data);
    data.language = PSP_UTILITY_OSK_LANGUAGE_DEFAULT;
    data.lines = 1;
    data.unk_24 = 1;
    data.inputtype = PSP_UTILITY_OSK_INPUTTYPE_ALL;
    data.desc = desc;
    data.intext = intext;
    data.outtextlength = 256;
    data.outtextlimit = 120;
    data.outtext = outtext;

    SceUtilityOskParams params;
    fill_common(&params.base, sizeof(params));
    params.datacount = 1;
    params.data = &data;

    if (sceUtilityOskInitStart(&params) < 0) return false;
    for (;;) {
        int status = sceUtilityOskGetStatus();
        if (status == PSP_UTILITY_DIALOG_NONE) break;
        gfx_frame_begin(GFX_RGBA(0, 0, 0, 255));
        if (draw_bg) draw_bg();
        if (status == PSP_UTILITY_DIALOG_VISIBLE) {
            gfx_frame_end_hook(true, osk_update);
        } else {
            if (status == PSP_UTILITY_DIALOG_QUIT) sceUtilityOskShutdownStart();
            gfx_frame_end(true);
        }
    }
    if (data.result == PSP_UTILITY_OSK_RESULT_CANCELLED) return false;
    utf16_to_utf8(outtext, out, out_size);
    return out[0] != 0;
}
