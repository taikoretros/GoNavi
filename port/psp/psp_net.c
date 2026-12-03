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

void psp_net_connect(int profile) {
    if (g_state == PSPNET_OFF && !psp_net_init()) return;
    if (g_state == PSPNET_CONNECTED || g_state == PSPNET_CONNECTING) return;
    if (!psp_net_switch_on()) {
        g_state = PSPNET_FAILED;
        snprintf(g_status, sizeof g_status, "Wi-Fi switch is off");
        return;
    }
    if (profile < 1) profile = 1;
    int r = sceNetApctlConnect(profile);
    log_write("[PSPNET] connect profile %d: %08x\n", profile, r);
    if (r < 0) {
        g_state = PSPNET_FAILED;
        snprintf(g_status, sizeof g_status, "No saved connection %d", profile);
        return;
    }
    g_state = PSPNET_CONNECTING;
    g_last_apctl = -1;
    snprintf(g_status, sizeof g_status, "Connecting...");
}

void psp_net_disconnect(void) {
    if (g_state == PSPNET_OFF) return;
    sceNetApctlDisconnect();
    g_state = PSPNET_IDLE;
    g_ip[0] = 0;
    snprintf(g_status, sizeof g_status, "Wi-Fi not connected");
}

PspNetState psp_net_poll(void) {
    if (g_state == PSPNET_OFF) return g_state;
    int st = 0;
    if (sceNetApctlGetState(&st) < 0) return g_state;
    if (st != g_last_apctl) {
        log_write("[PSPNET] apctl state %d\n", st);
        g_last_apctl = st;
    }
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
            log_write("[PSPNET] connected, ip %s\n", g_ip);
        }
        g_state = PSPNET_CONNECTED;
    } else if (st == PSP_NET_APCTL_STATE_DISCONNECTED) {
        if (g_state == PSPNET_CONNECTING && g_last_apctl == st) {
            /* still waiting for the first transition, or it gave up */
        }
        if (g_state == PSPNET_CONNECTED) {
            g_state = PSPNET_IDLE;
            g_ip[0] = 0;
            snprintf(g_status, sizeof g_status, "Wi-Fi lost");
        }
    } else {
        if (g_state != PSPNET_CONNECTED) {
            g_state = PSPNET_CONNECTING;
            snprintf(g_status, sizeof g_status, "Connecting (%d)...", st);
        }
    }
    return g_state;
}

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
    g_state = PSPNET_CONNECTING;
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
