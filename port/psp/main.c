/*
 * main.c  --  GoNavi: GPS navigation for the PSP Go (the PSP sibling of 3DS Navi).
 *
 * The same navigator as the 3DS app, on one 480x272 screen with buttons instead of
 * touch. Everything below the UI is the 3DS code compiled unchanged: tiles and
 * HTTPS (network.c), routing (nav.c, route.c), spoken guidance (nav_guidance.c,
 * voice.c), the phone GPS link (gps.c, gps_nmea.c, gps_server.c), speed camera
 * alerts (alerts.c, alerts_ui.c), the speedometer and the retro navi panels.
 *
 * Controls (map):
 *   analog / d-pad  pan            L / R     zoom out / in
 *   SQUARE          follow GPS     CROSS     actions for the point under the cross
 *   TRIANGLE        menu           START     navigate (search, favourites)
 *   SELECT          map -> navi view -> speedometer -> map
 *   CIRCLE          back; on the map while routing, repeat the instruction
 */
#include <pspkernel.h>
#include <pspctrl.h>
#include <psppower.h>
#include <psputility.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include <3ds.h>
#include "gfx.h"
#include "tiles.h"
#include "psp_net.h"
#include "ctru_shim.h"
#include "app_info.h"

#include "platform.h"
#include "logging.h"
#include "network.h"
#include "app_settings.h"
#include "gps.h"
#include "gps_sim.h"
#include "speedo.h"
#include "speedo_ui.h"
#include "speedo_render.h"
#include "route.h"
#include "nav.h"
#include "nav_guidance.h"
#include "navi_retro.h"
#include "voice.h"
#include "beep.h"
#include "alerts.h"
#include "qrcode.h"
#include "ui_text.h"
/* The app half of alerts_ui.h is declared for the 3DS build only; alerts_ui.c is
 * compiled with __3DS__ for the PSP (see the Makefile), so declare it here too. */
#define __3DS__
#include "alerts_ui.h"
#undef __3DS__

PSP_MODULE_INFO(APP_NAME, 0, 1, 0);
PSP_MAIN_THREAD_ATTR(PSP_THREAD_ATTR_USER | PSP_THREAD_ATTR_VFPU);
/* All free user memory but 8 MB, which stays for thread stacks, the network modules and
 * the system dialogs. Sized at start, so it works whether or not the firmware grants the
 * extra memory of the PSP-2000 and later (PARAM.SFO MEMSIZE=1, see the Makefile). */
PSP_HEAP_SIZE_KB(-1);
PSP_HEAP_THRESHOLD_SIZE_KB(8192);   /* libcglue: a negative size means "all free memory but the threshold" */
PSP_MAIN_THREAD_STACK_SIZE_KB(512);

#define APP_DIR        "sdmc:/3ds_google_maps"
#define SETTINGS_FILE  APP_DIR "/settings.cfg"
#define PSP_CFG_FILE   APP_DIR "/psp.cfg"
#define FAVORITES_FILE APP_DIR "/favorites.txt"
#define GPS_CFG_FILE   APP_DIR "/gps.cfg"
#define SHOT_DIR       APP_DIR "/shots"

#define W GFX_W
#define H GFX_H
#define FOLLOW_ZOOM 16
#define MIN_ZOOM 2
#define MAX_ZOOM 19
#define MAX_RECENTS 10
#define MAX_FAVORITES 16
#define PICK_MAX 8
#define SETTINGS_SAVE_MS 30000
#define STATUS_MS 3500

/* ---- colours -------------------------------------------------------------- */
#define C_WHITE   GFX_RGBA(255, 255, 255, 255)
#define C_BLACK   GFX_RGBA(0, 0, 0, 255)
#define C_PANEL   GFX_RGBA(18, 24, 33, 235)
#define C_PANEL2  GFX_RGBA(30, 39, 52, 245)
#define C_ROW_SEL GFX_RGBA(31, 104, 196, 255)
#define C_DIM     GFX_RGBA(150, 160, 175, 255)
#define C_ACCENT  GFX_RGBA(64, 168, 255, 255)
#define C_BLUE    GFX_RGBA(26, 92, 158, 240)
#define C_ORANGE  GFX_RGBA(158, 66, 31, 240)
#define C_GREEN   GFX_RGBA(60, 190, 110, 255)
#define C_RED     GFX_RGBA(220, 70, 60, 255)

/* ---- state ---------------------------------------------------------------- */

typedef struct {
    double lat, lon;
    char name[96];
} Place;

typedef enum {
    SCR_MAP = 0,
    SCR_MENU,
    SCR_NAVIGATE,
    SCR_RESULTS,
    SCR_PLACE,
    SCR_ROUTE,
    SCR_SETTINGS,
    SCR_SPEEDO,
    SCR_RETRO,
    SCR_PAIR,
    SCR_ABOUT,
} Screen;

typedef enum { GPSMODE_AUTO = 0, GPSMODE_APP, GPSMODE_BROWSER, GPSMODE_SIM, GPSMODE_COUNT } GpsMode;

static Screen g_screen = SCR_MAP;
static bool g_speed_widget = true;   /* speedometer on the map, kept in psp.cfg */
static bool g_exit = false;

/* map camera */
static double g_lat = 24.4539, g_lon = 54.3773;   /* Abu Dhabi, as the 3DS default */
static int g_zoom = 14;
static bool g_follow = false;
static float g_rot = 0.0f;           /* current map rotation, radians */
static float g_zoom_anim = 1.0f;     /* scale easing after a zoom step */

/* settings */
static bool g_night = false;
static bool g_heading_up = false;
static bool g_alerts_on = true;
static int g_voice_lang = VOICE_LANG_OFF;
static int g_smoothing = SPEEDO_SMOOTHING_DEFAULT;
static GpsMode g_gps_mode = GPSMODE_AUTO;
static int g_wifi_profile = 1;
static bool g_cpu_333 = true;
static bool g_disk_cache = true;

/* GPS, speedo, nav */
static Speedo g_speedo;
static GuideState g_guide;
static bool g_gps_started = false;
static bool g_followed_first_fix = false;
static bool g_route_waiting = false;
static u64 g_settings_saved_ms = 0;
static NaviInfo g_navi;
static float g_retro_heading = 0.0f;
static bool g_retro_bottom = false;
static u64 g_marked_ms = 0;

/* simulated drive */
static bool g_sim_on = false;
static GpsSim g_sim;
static bool g_sim_on_route = false;
static double g_sim_along = 0.0;
static u64 g_sim_last_ms = 0, g_sim_next_fix_ms = 0;
static u32 g_sim_seq = 0;

/* places */
static Place g_recents[MAX_RECENTS];
static int g_recent_count = 0;
static Place g_favorites[MAX_FAVORITES];
static int g_favorite_count = 0;
static Place g_results[PICK_MAX];
static int g_result_count = 0;
static Place g_place;             /* point picked on the map */
static bool g_place_named = false;

/* lists */
static int g_sel = 0, g_scroll = 0;
static int g_about_page = 0;

/* status line */
static char g_status[96] = "";
static u64 g_status_ms = 0;

/* input */
static u32 g_held = 0, g_down = 0, g_prev = 0;
static int g_ax = 0, g_ay = 0;     /* analog, -128..127 after dead zone */
static u64 g_repeat_ms = 0;

/* QR */
static uint8_t g_qr[QR_MAX_MODULES * QR_MAX_MODULES];
static int g_qr_size = 0;
static char g_qr_text[64] = "";

/* ---- forward ------------------------------------------------------------- */
static void save_settings(void);
static void set_status(const char *msg);
static void draw_map_screen(void);

/* ---- small helpers -------------------------------------------------------- */

static void set_status(const char *msg) {
    snprintf(g_status, sizeof g_status, "%s", msg ? msg : "");
    g_status_ms = osGetTime();
    log_write("[UI] %s\n", g_status);
}

static void format_distance(char *out, size_t n, float m) {
    if (m < 0) m = 0;
    if (m < 1000.0f) snprintf(out, n, "%d m", (int)(m / 10.0f + 0.5f) * 10);
    else if (m < 10000.0f) snprintf(out, n, "%.1f km", m / 1000.0f);
    else snprintf(out, n, "%d km", (int)(m / 1000.0f + 0.5f));
}

static void format_eta(char *out, size_t n, float remaining_s) {
    time_t arrive = time(NULL) + (time_t)remaining_s;
    struct tm *lt = localtime(&arrive);
    if (lt) snprintf(out, n, "%02d:%02d", lt->tm_hour, lt->tm_min);
    else snprintf(out, n, "--:--");
}

/* ui_text is what the shared drawing modules call. The 3DS system font at scale 1
 * has a 30 px line; Roboto Condensed at 26 px matches its cap height. */
void ui_text(float x, float y, float scale, u32 color, u32 flags, const char *text) {
    gfx_text(x, y, 26.0f * scale, color, flags & (GFX_ALIGN_MASK | GFX_AT_BASELINE), text);
}

static float text(float x, float y, float px, u32 c, unsigned flags, const char *s) {
    return gfx_text(x, y, px, c, flags, s);
}

static void ensure_dirs(void) {
    mkdir(APP_DIR, 0777);
}

/* ---- persistence ---------------------------------------------------------- */

static void psp_cfg_load(void) {
    FILE *f = fopen(PSP_CFG_FILE, "r");
    if (!f) return;
    char line[128];
    while (fgets(line, sizeof line, f)) {
        char key[32];
        int v;
        if (sscanf(line, "%31[^=]=%d", key, &v) != 2) continue;
        if (!strcmp(key, "gps_mode") && v >= 0 && v < GPSMODE_COUNT) g_gps_mode = (GpsMode)v;
        else if (!strcmp(key, "wifi_profile") && v >= 1 && v <= 10) g_wifi_profile = v;
        else if (!strcmp(key, "cpu_333")) g_cpu_333 = v != 0;
        else if (!strcmp(key, "disk_cache")) g_disk_cache = v != 0;
        else if (!strcmp(key, "speed_widget")) g_speed_widget = v != 0;
    }
    fclose(f);
}

static void psp_cfg_save(void) {
    FILE *f = fopen(PSP_CFG_FILE, "w");
    if (!f) return;
    fprintf(f, "gps_mode=%d\nwifi_profile=%d\ncpu_333=%d\ndisk_cache=%d\nspeed_widget=%d\n",
            (int)g_gps_mode, g_wifi_profile, g_cpu_333 ? 1 : 0, g_disk_cache ? 1 : 0,
            g_speed_widget ? 1 : 0);
    fclose(f);
}

static void save_settings(void) {
    AppSettings s;
    app_settings_defaults(&s);
    app_settings_load(SETTINGS_FILE, &s);   /* keep the 3DS-only fields as they were */
    s.use_mph = false;
    s.heading_up = g_heading_up;
    s.night_mode = g_night;
    s.alerts_on = g_alerts_on;
    s.speedo_smoothing = g_smoothing;
    s.voice_lang = g_voice_lang;
    s.lat = g_lat;
    s.lon = g_lon;
    s.zoom = g_zoom;
    ensure_dirs();
    app_settings_save(SETTINGS_FILE, &s);
    psp_cfg_save();
    g_settings_saved_ms = osGetTime();
}

static void favorites_save(void) {
    ensure_dirs();
    FILE *f = fopen(FAVORITES_FILE, "wb");
    if (!f) return;
    for (int i = 0; i < g_favorite_count; i++) {
        char clean[96];
        size_t o = 0;
        for (const char *p = g_favorites[i].name; *p && o + 1 < sizeof clean; p++) {
            char c = *p;
            if (c == '\r' || c == '\n' || c == '\t') c = ' ';
            clean[o++] = c;
        }
        clean[o] = 0;
        fprintf(f, "%.8f\t%.8f\t%s\n", g_favorites[i].lat, g_favorites[i].lon, clean);
    }
    fclose(f);
}

static void favorites_load(void) {
    g_favorite_count = 0;
    FILE *f = fopen(FAVORITES_FILE, "rb");
    if (!f) return;
    char line[256];
    while (fgets(line, sizeof line, f) && g_favorite_count < MAX_FAVORITES) {
        char *t1 = strchr(line, '\t');
        if (!t1) continue;
        char *t2 = strchr(t1 + 1, '\t');
        if (!t2) continue;
        *t1 = *t2 = 0;
        char *name = t2 + 1;
        name[strcspn(name, "\r\n")] = 0;
        if (!name[0]) continue;
        Place *p = &g_favorites[g_favorite_count++];
        p->lat = strtod(line, NULL);
        p->lon = strtod(t1 + 1, NULL);
        snprintf(p->name, sizeof p->name, "%s", name);
    }
    fclose(f);
}

static void place_list_add(Place *list, int *count, int max, const char *name, double lat, double lon) {
    if (!name || !name[0]) name = "(place)";
    for (int i = 0; i < *count; i++) {
        if (!strcmp(list[i].name, name) && fabs(list[i].lat - lat) < 1e-6 && fabs(list[i].lon - lon) < 1e-6) {
            Place t = list[i];
            for (int j = i; j > 0; j--) list[j] = list[j - 1];
            list[0] = t;
            return;
        }
    }
    for (int j = (*count < max ? *count : max - 1); j > 0; j--) list[j] = list[j - 1];
    memset(&list[0], 0, sizeof(Place));
    snprintf(list[0].name, sizeof list[0].name, "%s", name);
    list[0].lat = lat;
    list[0].lon = lon;
    if (*count < max) (*count)++;
}

/* ---- geocoding (Nominatim, as the 3DS app) -------------------------------- */

static bool url_encode(const char *in, char *out, size_t n) {
    size_t o = 0;
    static const char *hex = "0123456789ABCDEF";
    for (; *in; in++) {
        unsigned char c = (unsigned char)*in;
        bool keep = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
                    c == '-' || c == '_' || c == '.' || c == '~';
        if (keep) { if (o + 1 >= n) return false; out[o++] = (char)c; }
        else { if (o + 3 >= n) return false; out[o++] = '%'; out[o++] = hex[c >> 4]; out[o++] = hex[c & 15]; }
    }
    out[o] = 0;
    return true;
}

static const char *skip_ws(const char *p, const char *end) {
    while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) p++;
    return p;
}

static bool json_string(const char *start, const char *end, const char *key, char *out, size_t n) {
    const char *f = strstr(start, key);
    if (!f || f >= end) return false;
    const char *p = strchr(f, ':');
    if (!p || p >= end) return false;
    p = skip_ws(p + 1, end);
    if (p >= end || *p != '"') return false;
    p++;
    size_t len = 0;
    while (p < end && *p != '"') {
        if (*p == '\\' && p + 1 < end) p++;
        if (len + 1 < n) out[len++] = *p;
        p++;
    }
    out[len] = 0;
    /* drop a character cut in half by the buffer */
    while (len > 0 && ((unsigned char)out[len - 1] & 0xC0) == 0x80) len--;
    if (len > 0 && ((unsigned char)out[len - 1] & 0xC0) == 0xC0) out[len - 1] = 0;
    return out[0] != 0;
}

static int parse_results(const char *json, size_t size, Place *out, int max) {
    const char *end = json + size, *p = json;
    const char *arr = strchr(p, '[');
    if (!arr) return 0;
    p = arr + 1;
    int count = 0;
    while (p < end && count < max) {
        const char *lat_k = strstr(p, "\"lat\"");
        if (!lat_k) break;
        const char *lon_k = strstr(lat_k, "\"lon\"");
        if (!lon_k) break;
        const char *name_k = strstr(lon_k, "\"display_name\"");
        if (!name_k) break;
        const char *q = strchr(lat_k, ':');
        if (!q) break;
        q = skip_ws(q + 1, end);
        if (*q == '"') q++;
        double lat = strtod(q, NULL);
        q = strchr(lon_k, ':');
        if (!q) break;
        q = skip_ws(q + 1, end);
        if (*q == '"') q++;
        double lon = strtod(q, NULL);
        if (!(lat >= -90 && lat <= 90) || !(lon >= -180 && lon <= 180)) break;
        if (!json_string(name_k, end, "\"display_name\"", out[count].name, sizeof out[count].name)) break;
        out[count].lat = lat;
        out[count].lon = lon;
        count++;
        p = name_k + 14;
    }
    return count;
}

typedef struct {
    char url[600];
    volatile bool done;
    bool ok;
    u8 *buf;
    u32 size;
} HttpJob;

static HttpJob g_job;

static void http_thread(void *arg) {
    HttpJob *j = (HttpJob *)arg;
    j->ok = download_url(j->url, &j->buf, &j->size);
    j->done = true;
}

static void draw_busy(const char *what);

/* Runs a request on a worker while drawing a "busy" frame; CIRCLE gives up. */
static bool http_get_ui(const char *url, const char *what, u8 **buf, u32 *size) {
    memset(&g_job, 0, sizeof g_job);
    snprintf(g_job.url, sizeof g_job.url, "%s", url);
    Thread t = threadCreate(http_thread, &g_job, 256 * 1024, 0x32, -2, false);
    if (!t) return false;
    while (!g_job.done) {
        SceCtrlData pad;
        sceCtrlPeekBufferPositive(&pad, 1);
        draw_busy(what);
        if (pad.Buttons & PSP_CTRL_CIRCLE) {
            threadDetach(t);
            set_status("Cancelled");
            return false;   /* the job is static: its late result is ignored */
        }
    }
    threadJoin(t, U64_MAX);
    threadFree(t);
    if (!g_job.ok || !g_job.buf) {
        if (g_job.buf) free(g_job.buf);
        return false;
    }
    u8 *b = realloc(g_job.buf, g_job.size + 1);
    if (!b) { free(g_job.buf); return false; }
    b[g_job.size] = 0;
    *buf = b;
    *size = g_job.size;
    return true;
}

/* Place names in the PSP's language when the font can draw it (Latin script),
 * else English: local names in Arabic or Japanese would show as boxes. */
static const char *name_language(void) {
    int lang = 1;
    sceUtilityGetSystemParamInt(PSP_SYSTEMPARAM_ID_INT_LANGUAGE, &lang);
    switch (lang) {
        case PSP_SYSTEMPARAM_LANGUAGE_FRENCH: return "fr";
        case PSP_SYSTEMPARAM_LANGUAGE_SPANISH: return "es";
        case PSP_SYSTEMPARAM_LANGUAGE_GERMAN: return "de";
        case PSP_SYSTEMPARAM_LANGUAGE_ITALIAN: return "it";
        case PSP_SYSTEMPARAM_LANGUAGE_DUTCH: return "nl";
        case PSP_SYSTEMPARAM_LANGUAGE_PORTUGUESE: return "pt";
        default: return "en";
    }
}

static int geocode(const char *query) {
    char enc[256], url[600];
    if (!url_encode(query, enc, sizeof enc)) return 0;
    double lat = g_lat, lon = g_lon;
    if (gps_has_fix()) gps_get_position(&lat, &lon);
    snprintf(url, sizeof url,
             "https://nominatim.openstreetmap.org/search?format=jsonv2&accept-language=%s&limit=%d&q=%s&viewbox=%.4f,%.4f,%.4f,%.4f",
             name_language(), PICK_MAX, enc, lon - 1.5, lat + 1.5, lon + 1.5, lat - 1.5);
    u8 *buf = NULL;
    u32 size = 0;
    if (!http_get_ui(url, "Searching...", &buf, &size)) return -1;
    int n = parse_results((const char *)buf, size, g_results, PICK_MAX);
    free(buf);
    return n;
}

static bool reverse_geocode(double lat, double lon, char *out, size_t n) {
    char url[256];
    snprintf(url, sizeof url, "https://nominatim.openstreetmap.org/reverse?format=jsonv2&accept-language=%s&zoom=18&lat=%.6f&lon=%.6f",
             name_language(), lat, lon);
    u8 *buf = NULL;
    u32 size = 0;
    if (!http_get_ui(url, "Looking up this place...", &buf, &size)) return false;
    bool ok = json_string((const char *)buf, (const char *)buf + size, "\"display_name\"", out, n);
    free(buf);
    return ok;
}

/* ---- EMU_TEST script ---------------------------------------------------- */
/*
 * <dev>/GoNavi/psp_test.txt (test builds only), one command per line:
 *   wait N | press BTN[+BTN] | hold BTN N | analog X Y N | shot NAME | type TEXT |
 *   sim on|off | goto LAT LON ZOOM | log TEXT | end
 * Buttons: UP DOWN LEFT RIGHT CROSS CIRCLE SQUARE TRIANGLE L R START SELECT.
 */
#ifdef EMU_TEST
static FILE *g_script = NULL;
static int g_script_wait = 0;
static u32 g_script_buttons = 0;
static int g_script_hold = 0;
static int g_script_ax = 0, g_script_ay = 0, g_script_analog = 0;
static char g_script_type[128] = "";
static bool g_script_has_type = false;
static bool g_script_shot_pending = false;
static char g_script_shot_name[64];
static void sim_set(bool on);

static u32 btn_from_name(const char *s) {
    static const struct { const char *n; u32 b; } t[] = {
        {"UP", PSP_CTRL_UP}, {"DOWN", PSP_CTRL_DOWN}, {"LEFT", PSP_CTRL_LEFT}, {"RIGHT", PSP_CTRL_RIGHT},
        {"CROSS", PSP_CTRL_CROSS}, {"CIRCLE", PSP_CTRL_CIRCLE}, {"SQUARE", PSP_CTRL_SQUARE},
        {"TRIANGLE", PSP_CTRL_TRIANGLE}, {"L", PSP_CTRL_LTRIGGER}, {"R", PSP_CTRL_RTRIGGER},
        {"START", PSP_CTRL_START}, {"SELECT", PSP_CTRL_SELECT},
    };
    u32 b = 0;
    char buf[64];
    snprintf(buf, sizeof buf, "%s", s);
    for (char *tok = strtok(buf, "+"); tok; tok = strtok(NULL, "+")) {
        for (size_t i = 0; i < sizeof t / sizeof t[0]; i++) if (!strcmp(tok, t[i].n)) b |= t[i].b;
    }
    return b;
}

/* Called once per frame before input is read. */
static void script_step(void) {
    if (!g_script) return;
    if (g_script_hold > 0) { g_script_hold--; if (g_script_hold == 0) g_script_buttons = 0; return; }
    if (g_script_analog > 0) { g_script_analog--; if (g_script_analog == 0) g_script_ax = g_script_ay = 0; return; }
    if (g_script_wait > 0) { g_script_wait--; return; }
    char line[192];
    while (fgets(line, sizeof line, g_script)) {
        line[strcspn(line, "\r\n")] = 0;
        if (!line[0] || line[0] == '#') continue;
        char cmd[16] = "", arg[160] = "";
        sscanf(line, "%15s %159[^\n]", cmd, arg);
        log_write("[TEST] %s\n", line);
        if (!strcmp(cmd, "wait")) { g_script_wait = atoi(arg); return; }
        if (!strcmp(cmd, "press")) { g_script_buttons = btn_from_name(arg); g_script_hold = 2; return; }
        if (!strcmp(cmd, "hold")) {
            char b[64]; int n = 1;
            sscanf(arg, "%63s %d", b, &n);
            g_script_buttons = btn_from_name(b); g_script_hold = n; return;
        }
        if (!strcmp(cmd, "analog")) { sscanf(arg, "%d %d %d", &g_script_ax, &g_script_ay, &g_script_analog); return; }
        if (!strcmp(cmd, "shot")) { snprintf(g_script_shot_name, sizeof g_script_shot_name, "%s", arg); g_script_shot_pending = true; return; }
        if (!strcmp(cmd, "type")) { snprintf(g_script_type, sizeof g_script_type, "%s", arg); g_script_has_type = true; continue; }
        if (!strcmp(cmd, "sim")) { sim_set(!strcmp(arg, "on")); continue; }
        if (!strcmp(cmd, "goto")) {
            double la, lo; int z;
            if (sscanf(arg, "%lf %lf %d", &la, &lo, &z) == 3) { g_lat = la; g_lon = lo; g_zoom = z; g_follow = false; }
            continue;
        }
        if (!strcmp(cmd, "netdrop")) { psp_net_test_drop(); continue; }
        if (!strcmp(cmd, "log")) continue;
        if (!strcmp(cmd, "end")) break;
    }
    fclose(g_script);
    g_script = NULL;
    g_exit = true;
}

static void script_after_frame(void) {
    if (g_script_shot_pending) {
        g_script_shot_pending = false;
        mkdir(SHOT_DIR, 0777);
        char path[128], b[160];
        snprintf(path, sizeof path, SHOT_DIR "/%s.ppm", g_script_shot_name);
        gfx_screenshot(ctru_path(path, b, sizeof b));
    }
}
#endif

static bool app_osk(const char *title, const char *initial, char *out, size_t n) {
#ifdef EMU_TEST
    if (g_script_has_type) {
        g_script_has_type = false;
        snprintf(out, n, "%s", g_script_type);
        return out[0] != 0;
    }
#endif
    return psp_osk(title, initial, out, n, draw_map_screen);
}

/* ---- input ---------------------------------------------------------------- */

static void read_input(void) {
    SceCtrlData pad;
    sceCtrlPeekBufferPositive(&pad, 1);
    u32 b = pad.Buttons;
    int ax = (int)pad.Lx - 128, ay = (int)pad.Ly - 128;
#ifdef EMU_TEST
    if (g_script) { b = g_script_buttons; ax = g_script_ax; ay = g_script_ay; }
#endif
    const int dz = 32;
    g_ax = abs(ax) < dz ? 0 : (ax > 0 ? ax - dz : ax + dz);
    g_ay = abs(ay) < dz ? 0 : (ay > 0 ? ay - dz : ay + dz);
    g_held = b;
    g_down = b & ~g_prev;
    /* auto-repeat on the d-pad for lists */
    u64 now = osGetTime();
    u32 dirs = b & (PSP_CTRL_UP | PSP_CTRL_DOWN | PSP_CTRL_LEFT | PSP_CTRL_RIGHT);
    if (g_down & dirs) g_repeat_ms = now + 350;
    else if (dirs && now >= g_repeat_ms) { g_down |= dirs; g_repeat_ms = now + 90; }
    g_prev = b;
}

static bool pressed(u32 btn) { return (g_down & btn) != 0; }

/* ---- GPS and simulated drive ---------------------------------------------- */

static GpsSourceMode gps_mode_to_source(GpsMode m) {
    switch (m) {
        case GPSMODE_APP: return GPS_SOURCE_NMEA_CLIENT;
        case GPSMODE_BROWSER: return GPS_SOURCE_HTTPS_SERVER;
        case GPSMODE_SIM: return GPS_SOURCE_SIMULATED;
        default: return GPS_SOURCE_AUTO;
    }
}

static const char *gps_mode_name(GpsMode m) {
    static const char *names[] = { "Auto (app + browser)", "Phone app (NMEA)", "Phone browser", "Simulated drive" };
    return names[m];
}

static void gps_restart(void) {
    if (g_gps_started) gps_cleanup();
    g_gps_started = false;
    g_sim_on = false;
    gps_set_source_mode(gps_mode_to_source(g_gps_mode));
    if (g_gps_mode == GPSMODE_SIM) {
        g_sim_on = true;
        g_sim_on_route = false;
        g_sim_last_ms = 0;
        g_sim_next_fix_ms = 0;
        GpsSimConfig cfg;
        gps_sim_default_config(&cfg);
        cfg.start_lat = g_lat;
        cfg.start_lon = g_lon;
        cfg.loop = true;
        gps_sim_init(&g_sim, &cfg, osGetTime());
        g_gps_started = true;
        set_status("Simulated drive on");
        return;
    }
    if (psp_net_poll() == PSPNET_CONNECTED) {
        g_gps_started = gps_init();
        log_write("[GPS] started mode %d: %d\n", (int)g_gps_mode, g_gps_started);
    }
}

#ifdef EMU_TEST
static void sim_set(bool on) {
    g_gps_mode = on ? GPSMODE_SIM : GPSMODE_AUTO;
    gps_restart();
}
#endif

/* The simulated drive follows the active route at a steady 50 km/h, or else does
 * gps_sim's loop around where the map is. */
static void sim_tick(void) {
    if (!g_sim_on) return;
    u64 now = osGetTime();
    if (nav_is_active() && nav_route()->point_count > 1) {
        const Route *r = nav_route();
        if (!g_sim_on_route) {
            g_sim_on_route = true;
            g_sim_along = 0;
            g_sim_last_ms = now;
        }
        double dt = (now - g_sim_last_ms) / 1000.0;
        g_sim_last_ms = now;
        const double speed = 13.9;
        g_sim_along += speed * dt;
        if (g_sim_along > r->total_m) g_sim_along = r->total_m;
        if (now < g_sim_next_fix_ms) return;
        g_sim_next_fix_ms = now + 1000;
        int i = 0;
        while (i + 1 < r->point_count - 1 && r->along_m[i + 1] < g_sim_along) i++;
        float seg = r->along_m[i + 1] - r->along_m[i];
        double t = seg > 0 ? (g_sim_along - r->along_m[i]) / seg : 0;
        if (t > 1) t = 1;
        double la = (r->lat_e6[i] + (r->lat_e6[i + 1] - r->lat_e6[i]) * t) / 1e6;
        double lo = (r->lon_e6[i] + (r->lon_e6[i + 1] - r->lon_e6[i]) * t) / 1e6;
        GpsFix fix;
        gps_fix_clear(&fix);
        fix.lat = la;
        fix.lon = lo;
        bool done = g_sim_along >= r->total_m;
        fix.speed_mps = done ? 0.0f : (float)speed;
        fix.heading_deg = route_segment_bearing(r, i);
        fix.accuracy_m = 5.0f;
        fix.seq = ++g_sim_seq;
        fix.rx_ms = now;
        gps_offer_fix(GPS_SRC_SIM, &fix);
        return;
    }
    g_sim_on_route = false;
    GpsFix fix;
    if (gps_sim_poll(&g_sim, now, &fix)) gps_offer_fix(GPS_SRC_SIM, &fix);
}

static void follow_gps(void) {
    double lat, lon;
    if (!gps_get_position(&lat, &lon)) {
        set_status("No GPS position yet");
        return;
    }
    g_follow = true;
    g_lat = lat;
    g_lon = lon;
    if (g_zoom < FOLLOW_ZOOM) g_zoom = FOLLOW_ZOOM;
}

static void speak(const VoiceUtterance *u, VoicePriority p) {
    voice_play(u, p);
}

static void speak_guidance(void) {
    if (g_voice_lang == VOICE_LANG_OFF) { nav_guidance_reset(&g_guide); return; }
    if (!nav_is_active()) return;
    const NavState *nav = nav_state();
    if (nav->off_route) return;
    GuideInstruction gi;
    nav_guidance_get(nav_route(), nav, &gi);
    GuideEvent ev = nav_guidance_tick(&g_guide, &gi);
    if (ev == GUIDE_EVENT_NONE) return;
    VoiceUtterance u;
    if (voice_compose((VoiceLang)g_voice_lang, &gi, ev, &u)) speak(&u, voice_priority_for(ev));
}

static int local_hour(void) {
    time_t now = time(NULL);
    struct tm *lt = localtime(&now);
    return lt ? lt->tm_hour : -1;
}

static void speak_status(void) {
    if (g_voice_lang == VOICE_LANG_OFF) return;
    bool routed = nav_is_active();
    bool off = routed && nav_state()->off_route;
    GuideEvent ev = nav_guidance_status(&g_guide, routed, off, gps_has_fix(), osGetTime());
    if (ev == GUIDE_EVENT_NONE) return;
    VoiceLang lang = (VoiceLang)g_voice_lang;
    VoiceUtterance u;
    bool ok = ev == GUIDE_EVENT_START ? voice_compose_start(lang, local_hour(), &u) : voice_compose(lang, NULL, ev, &u);
    if (ok) speak(&u, voice_priority_for(ev));
}

static void speak_repeat(void) {
    if (g_voice_lang == VOICE_LANG_OFF || !nav_is_active()) return;
    GuideInstruction gi;
    nav_guidance_get(nav_route(), nav_state(), &gi);
    int hour = -1, minute = -1;
    if (gi.remaining_s > 0) {
        time_t a = time(NULL) + (time_t)gi.remaining_s;
        struct tm *lt = localtime(&a);
        if (lt) { hour = lt->tm_hour; minute = lt->tm_min; }
    }
    VoiceUtterance u;
    if (voice_compose_repeat((VoiceLang)g_voice_lang, &gi, hour, minute, &u)) speak(&u, VOICE_PRIO_NORMAL);
}

static void apply_alerts_setting(void) {
    static const AlertType types[] = { ALERT_CAMERA, ALERT_RED_LIGHT, ALERT_BUMP, ALERT_RUMBLE, ALERT_HAZARD };
    AlertsEngine *e = alerts_app_engine();
    if (!e) return;
    for (size_t i = 0; i < sizeof types / sizeof types[0]; i++) alerts_engine_set_type_enabled(e, types[i], g_alerts_on);
}

static void poll_gps_and_nav(void) {
    static u64 next_try = 0;
    if (!g_gps_started && g_gps_mode != GPSMODE_SIM && psp_net_poll() == PSPNET_CONNECTED && osGetTime() >= next_try) {
        next_try = osGetTime() + 5000;   /* a failed start is retried, but not every frame */
        gps_restart();
    }
    sim_tick();

    GpsFix fix;
    bool new_fix = gps_get_fix(&fix) && fix.seq != g_speedo.last_seq;
    if (!gps_has_fix()) g_followed_first_fix = false;
    if (new_fix && !g_followed_first_fix) {
        g_followed_first_fix = true;
        if (g_screen == SCR_PAIR) g_screen = SCR_MAP;
        follow_gps();
        set_status("GPS connected");
    }
    if (new_fix) {
        speedo_feed(&g_speedo, &fix);
        if (nav_on_fix(&fix)) set_status("Off route, recalculating");
        speak_guidance();
        AlertsInput in = { fix.lat, fix.lon, g_speedo.speed_mps, g_speedo.heading_deg,
                           g_speedo.has_heading, fix.accuracy_m, osGetTime() };
        bool routed = nav_is_active();
        alerts_app_on_fix(&in, routed ? nav_route() : NULL, routed ? nav_state() : NULL);
    }
    speedo_tick(&g_speedo, osGetTime());
    speak_status();
    alerts_app_tick(osGetTime());

    switch (nav_poll_request()) {
        case NAV_REQUEST_READY:
            set_status(g_route_waiting ? "Route ready" : "Route updated");
            navi_retro_reset();
            if (g_route_waiting) {
                g_route_waiting = false;
                if (gps_has_fix()) follow_gps();
                else {
                    const Route *r = nav_route();
                    g_lat = r->lat_e6[0] / 1e6;
                    g_lon = r->lon_e6[0] / 1e6;
                    g_zoom = FOLLOW_ZOOM;
                }
            }
            break;
        case NAV_REQUEST_FAILED:
            g_route_waiting = false;
            set_status("No route found, try again");
            break;
        default:
            break;
    }

    if (osGetTime() - g_settings_saved_ms >= SETTINGS_SAVE_MS) save_settings();
}

static void start_route_to(const Place *dest) {
    double la = g_lat, lo = g_lon;
    if (gps_has_fix()) gps_get_position(&la, &lo);
    if (nav_request_route(la, lo, dest->lat, dest->lon, dest->name)) {
        g_route_waiting = true;
        place_list_add(g_recents, &g_recent_count, MAX_RECENTS, dest->name, dest->lat, dest->lon);
        if (g_voice_lang != VOICE_LANG_OFF) {
            VoiceUtterance u;
            if (voice_compose_search((VoiceLang)g_voice_lang, &u)) speak(&u, VOICE_PRIO_NORMAL);
        }
        set_status(gps_has_fix() ? "Finding route..." : "Finding route from the map centre...");
    } else {
        set_status("Route request failed");
    }
    g_screen = SCR_MAP;
}

/* ---- drawing: shared pieces ----------------------------------------------- */

static void draw_panel(float x, float y, float w, float h, const char *title) {
    gfx_rect(x, y, w, h, C_PANEL);
    if (title) {
        gfx_rect(x, y, w, 26, C_PANEL2);
        text(x + 10, y + 3, 17, C_WHITE, 0, title);
    }
}

/* Row list; labels and values come from the caller. Returns rows shown. */
typedef void (*RowFn)(int row, char *label, size_t ln, char *value, size_t vn);

static void draw_list(float x, float y, float w, float h, int count, int sel, int *scroll, RowFn fn) {
    const float rh = 24;
    int vis = (int)(h / rh);
    if (sel < *scroll) *scroll = sel;
    if (sel >= *scroll + vis) *scroll = sel - vis + 1;
    if (*scroll < 0) *scroll = 0;
    gfx_clip((int)x, (int)y, (int)w, (int)h);
    for (int i = 0; i < vis && *scroll + i < count; i++) {
        int row = *scroll + i;
        float ry = y + i * rh;
        char label[128] = "", value[64] = "";
        fn(row, label, sizeof label, value, sizeof value);
        if (row == sel) gfx_rect(x + 2, ry + 1, w - 4, rh - 2, C_ROW_SEL);
        float vw = value[0] ? gfx_text_width(15, value) + 14 : 0;
        gfx_clip((int)x, (int)y, (int)(w - vw), (int)h);
        text(x + 10, ry + 3, 15, label[0] == '-' ? C_DIM : C_WHITE, 0, label[0] == '-' ? label + 1 : label);
        gfx_clip((int)x, (int)y, (int)w, (int)h);
        if (value[0]) text(x + w - 10, ry + 3, 15, row == sel ? C_WHITE : C_ACCENT, GFX_ALIGN_RIGHT, value);
    }
    gfx_clip_reset();
    if (count > vis) {
        float th = h * vis / count;
        float ty = y + (h - th) * (*scroll) / (count - vis);
        gfx_rect(x + w - 3, ty, 2, th, C_DIM);
    }
}

static void draw_hints(const char *hints) {
    gfx_rect(0, H - 18, W, 18, GFX_RGBA(10, 14, 20, 235));
    text(8, H - 17, 13, C_DIM, 0, hints);
}

static void draw_turn_arrow(float cx, float cy, float s, RouteTurn turn, u32 c) {
    static const float angles[] = { 0, 45, 90, 135, 180, -135, -90, -45 };
    if (turn == ROUTE_TURN_ARRIVE) {
        gfx_circle(cx, cy, 11 * s, c);
        gfx_circle(cx, cy, 5 * s, C_BLUE);
        return;
    }
    float a = angles[turn] * (float)M_PI / 180.0f;
    float dx = sinf(a), dy = -cosf(a);
    float tip_x = cx + dx * 15 * s, tip_y = cy + dy * 15 * s;
    float bx = cx + dx * 3 * s, by = cy + dy * 3 * s;
    gfx_line(cx, cy + 14 * s, cx, cy, 5 * s, c, c);
    gfx_circle(cx, cy, 2.5f * s, c);
    gfx_line(cx, cy, bx, by, 5 * s, c, c);
    gfx_tri(tip_x, tip_y, c, bx - dy * 9 * s, by + dx * 9 * s, c, bx + dy * 9 * s, by - dx * 9 * s, c);
}

/* ---- the map -------------------------------------------------------------- */

static float g_view_cy_override = 0;   /* set while the navi view draws its map */

static float view_cy_for_map(void) {
    if (g_view_cy_override > 0) return g_view_cy_override;
    return (g_follow && g_heading_up && nav_is_active()) ? H * 0.64f : H * 0.5f;
}

static void draw_route(double cwx, double cwy, float vcx, float vcy) {
    if (!nav_is_active()) return;
    const Route *r = nav_route();
    const NavState *nav = nav_state();
    if (r->point_count < 2) return;
    static float pts[ROUTE_MAX_POINTS * 2];
    int shift = ROUTE_PIXEL_ZOOM - g_zoom;
    double div = (double)(1 << shift);
    int split = nav->segment + 1;
    if (split > r->point_count) split = r->point_count;
    for (int i = 0; i < r->point_count; i++) {
        pts[i * 2] = (float)(r->pixel_x[i] / div - cwx);
        pts[i * 2 + 1] = (float)(r->pixel_y[i] / div - cwy);
    }
    gfx_push();
    gfx_translate(vcx, vcy);
    if (g_rot != 0) gfx_rotate(g_rot);
    gfx_scale(g_zoom_anim, g_zoom_anim);
    /* casing, then the line: behind grey, ahead blue */
    if (split >= 2) gfx_polyline(pts, split + 0, 6.0f, GFX_RGBA(120, 124, 132, 200));
    gfx_polyline(pts + (split - 1) * 2, r->point_count - (split - 1), 9.0f, GFX_RGBA(14, 60, 140, 230));
    gfx_polyline(pts + (split - 1) * 2, r->point_count - (split - 1), 6.0f, GFX_RGBA(48, 140, 255, 255));
    /* destination flag */
    int last = r->point_count - 1;
    float fx = pts[last * 2], fy = pts[last * 2 + 1];
    gfx_circle(fx, fy, 7, C_WHITE);
    gfx_circle(fx, fy, 5, C_RED);
    gfx_pop();
}

static void draw_gps_marker(double cwx, double cwy, float vcx, float vcy) {
    GpsFix fix;
    if (!gps_get_fix(&fix)) return;
    double la = fix.lat, lo = fix.lon;
    gps_get_predicted_position(&la, &lo);
    double wx, wy;
    geo_to_world(la, lo, g_zoom, &wx, &wy);
    bool stale = gps_fix_age_ms() > 5000;
    u32 dot = stale ? GFX_RGBA(140, 145, 153, 255) : GFX_RGBA(33, 120, 242, 255);
    gfx_push();
    gfx_translate(vcx, vcy);
    if (g_rot != 0) gfx_rotate(g_rot);
    gfx_scale(g_zoom_anim, g_zoom_anim);
    float x = (float)(wx - cwx), y = (float)(wy - cwy);
    if (fix.accuracy_m > 0) {
        double mpp = 40075016.686 * cos(fix.lat * M_PI / 180.0) / (double)(TILE_PX << g_zoom);
        float rad = (float)(fix.accuracy_m / mpp);
        if (rad >= 8 && rad < 200) gfx_circle(x, y, rad, GFX_RGBA(33, 120, 242, 46));
    }
    gfx_pop();
    /* the arrow is drawn upright in screen space */
    float sx, sy;
    {
        gfx_push();
        gfx_translate(vcx, vcy);
        if (g_rot != 0) gfx_rotate(g_rot);
        gfx_scale(g_zoom_anim, g_zoom_anim);
        gfx_transform_point(x, y, &sx, &sy);
        gfx_pop();
    }
    if (g_speedo.has_heading && !stale) {
        float a = g_speedo.heading_deg * (float)M_PI / 180.0f + g_rot;
        float dx = sinf(a), dy = -cosf(a);
        gfx_tri(sx + dx * 19, sy + dy * 19, C_WHITE, sx - dy * 10 - dx * 6, sy + dx * 10 - dy * 6, C_WHITE,
                sx + dy * 10 - dx * 6, sy - dx * 10 - dy * 6, C_WHITE);
        gfx_tri(sx + dx * 16, sy + dy * 16, dot, sx - dy * 8 - dx * 5, sy + dx * 8 - dy * 5, dot,
                sx + dy * 8 - dx * 5, sy - dx * 8 - dy * 5, dot);
    }
    gfx_circle(sx, sy, 8, C_WHITE);
    gfx_circle(sx, sy, 6, dot);
}

static void draw_nav_banner(void) {
    if (!nav_is_active()) {
        if (g_route_waiting) {
            gfx_rect(0, 0, W, 30, C_BLUE);
            text(W / 2, 5, 17, C_WHITE, GFX_ALIGN_CENTER, "Finding route...");
        }
        return;
    }
    const Route *r = nav_route();
    const NavState *nav = nav_state();
    if (r->step_count == 0) return;
    const RouteStep *step = &r->steps[nav->next_step];
    gfx_rect(0, 0, W, 54, nav->off_route ? C_ORANGE : C_BLUE);
    if (nav->off_route) {
        text(14, 15, 20, C_WHITE, 0, "Off route, recalculating");
        return;
    }
    gfx_rect(0, 0, 58, 54, GFX_RGBA(0, 0, 0, 60));
    draw_turn_arrow(29, 27, 1.35f, nav->arrived ? ROUTE_TURN_ARRIVE : step->turn, C_WHITE);
    if (nav->arrived) {
        text(70, 13, 22, C_WHITE, 0, "You have arrived");
        return;
    }
    char d[24], line[96], eta[16], rem[24];
    format_distance(d, sizeof d, nav->next_turn_m);
    text(68, 1, 26, C_WHITE, 0, d);
    gfx_clip(66, 0, 300, 54);
    text(68, 31, 16, GFX_RGBA(220, 232, 255, 255), 0, step->text);
    gfx_clip_reset();
    format_eta(eta, sizeof eta, nav->remaining_s);
    format_distance(rem, sizeof rem, nav->remaining_m);
    snprintf(line, sizeof line, "%s", eta);
    gfx_rect(W - 102, 0, 102, 54, GFX_RGBA(0, 0, 0, 50));
    text(W - 8, 4, 20, C_WHITE, GFX_ALIGN_RIGHT, line);
    text(W - 8, 30, 15, GFX_RGBA(220, 232, 255, 255), GFX_ALIGN_RIGHT, rem);
    (void)line;
}

static void draw_status_bar(void) {
    const float y = H - 22;
    gfx_rect(0, y, W, 22, GFX_RGBA(12, 16, 22, 225));
    char s[64];
    /* speed */
    SpeedoView v;
    speedo_view_from(&g_speedo, gps_is_connected(), &v);
    if (v.valid) snprintf(s, sizeof s, "%d km/h", v.speed_kmh);
    else snprintf(s, sizeof s, "-- km/h");
    text(8, y + 2, 16, C_WHITE, 0, s);
    /* GPS */
    GpsStatus gs;
    gps_get_status(&gs);
    bool live = gs.code == GPS_STATUS_LIVE_APP || gs.code == GPS_STATUS_LIVE_BROWSER || gs.code == GPS_STATUS_LIVE_SIM;
    gfx_circle(92, y + 11, 4, live ? C_GREEN : (g_gps_started ? GFX_RGBA(230, 180, 60, 255) : C_DIM));
    gfx_clip(100, (int)y, 200, 22);
    text(100, y + 3, 14, C_DIM, 0, g_sim_on ? "Simulated drive" : gs.text);
    gfx_clip_reset();
    /* Wi-Fi and clock */
    PspNetState ns = psp_net_poll();
    u32 wc = ns == PSPNET_CONNECTED ? C_GREEN : ns == PSPNET_CONNECTING ? GFX_RGBA(230, 180, 60, 255) : C_DIM;
    text(W - 120, y + 3, 14, wc, 0, ns == PSPNET_CONNECTED ? "Wi-Fi" : ns == PSPNET_CONNECTING ? "Wi-Fi..." : "Offline");
    time_t now = time(NULL);
    struct tm *lt = localtime(&now);
    if (lt) snprintf(s, sizeof s, "%02d:%02d", lt->tm_hour, lt->tm_min);
    else s[0] = 0;
    text(W - 8, y + 2, 16, C_WHITE, GFX_ALIGN_RIGHT, s);
    snprintf(s, sizeof s, "z%d", g_zoom);
    text(W - 62, y + 3, 14, C_DIM, 0, s);
}

static void draw_toast(void) {
    if (!g_status[0] || osGetTime() - g_status_ms > STATUS_MS) return;
    float w = gfx_text_width(16, g_status) + 24;
    float x = (W - w) / 2, y = H - 52;
    gfx_rect(x, y, w, 26, GFX_RGBA(0, 0, 0, 200));
    text(W / 2, y + 4, 16, C_WHITE, GFX_ALIGN_CENTER, g_status);
}

static void map_center_world(double *cwx, double *cwy) {
    geo_to_world(g_lat, g_lon, g_zoom, cwx, cwy);
}

static void draw_map_layer(void) {
    double cwx, cwy;
    map_center_world(&cwx, &cwy);
    float vcx = W * 0.5f, vcy = view_cy_for_map();
    tiles_draw(cwx, cwy, g_zoom, g_zoom_anim, g_rot, vcx, vcy, 0, 0, W, H, g_night);
    draw_route(cwx, cwy, vcx, vcy);
    /* alert icons: alerts_ui centres on the middle of the given screen size */
    if (g_alerts_on) {
        gfx_push();
        gfx_translate(vcx - W * 0.5f, vcy - H * 0.5f);
        alerts_ui_draw_icons(alerts_app_result(), g_lat, g_lon, g_zoom, -g_rot * 180.0f / (float)M_PI, W, H);
        gfx_pop();
    }
    draw_gps_marker(cwx, cwy, vcx, vcy);
    if (!g_follow) {
        u32 c = GFX_RGBA(20, 20, 20, 220);
        gfx_rect(vcx - 10, vcy - 1, 20, 2, c);
        gfx_rect(vcx - 1, vcy - 10, 2, 20, c);
    }
}

static void draw_map_screen(void) {
    draw_map_layer();
    draw_nav_banner();
    const AlertsResult *ar = g_alerts_on ? alerts_app_result() : NULL;
    float sign_x = 28;
    if (g_speed_widget) {
        /* Speed badge, bottom left: dark text on white, white on red when over the limit. */
        SpeedoView v;
        speedo_view_from(&g_speedo, gps_is_connected(), &v);
        bool over = ar && ar->over_limit;
        const float cx = 30, cy = H - 56, r = 24;
        gfx_circle(cx, cy, r + 2, GFX_RGBA(0, 0, 0, 90));
        gfx_circle(cx, cy, r, over ? GFX_RGBA(214, 48, 49, 255) : C_WHITE);
        char s[12];
        if (v.valid) snprintf(s, sizeof s, "%d", v.speed_kmh);
        else snprintf(s, sizeof s, "--");
        u32 tc = over ? C_WHITE : GFX_RGBA(32, 33, 36, 255);
        text(cx, cy - 16, 22, tc, GFX_ALIGN_CENTER, s);
        text(cx, cy + 5, 11, over ? C_WHITE : GFX_RGBA(95, 99, 104, 255), GFX_ALIGN_CENTER, "km/h");
        sign_x = cx + r + 26;
    }
    if (ar) {
        float by = nav_is_active() ? 60 : 8;
        alerts_ui_draw_banner(ar, false, W - 236 - 8, by);
        alerts_ui_draw_limit_sign(ar, false, sign_x, H - 56, 20);
    }
    /* north pointer when the map is turned */
    if (g_rot != 0) {
        float cx = W - 22, cy = nav_is_active() ? 74 : 22;
        gfx_circle(cx, cy, 13, GFX_RGBA(0, 0, 0, 150));
        gfx_push();
        gfx_translate(cx, cy);
        gfx_rotate(g_rot);
        gfx_tri(0, -10, C_RED, -5, 2, C_RED, 5, 2, C_RED);
        gfx_tri(0, 10, C_WHITE, -5, 2, C_WHITE, 5, 2, C_WHITE);
        gfx_pop();
    }
    const char *attr = "\xC2\xA9 OpenStreetMap contributors";
    float aw = gfx_text_width(11, attr) + 8;
    gfx_rect(W - aw, H - 36, aw, 14, GFX_RGBA(255, 255, 255, 150));
    text(W - 4, H - 36, 11, GFX_RGBA(30, 30, 30, 255), GFX_ALIGN_RIGHT, attr);
    draw_status_bar();
    draw_toast();
}

static void draw_busy(const char *what) {
    gfx_frame_begin(C_BLACK);
    draw_map_screen();
    gfx_rect(0, 0, W, H, GFX_RGBA(0, 0, 0, 120));
    draw_panel(W / 2 - 150, H / 2 - 36, 300, 72, NULL);
    text(W / 2, H / 2 - 24, 18, C_WHITE, GFX_ALIGN_CENTER, what);
    text(W / 2, H / 2 + 6, 14, C_DIM, GFX_ALIGN_CENTER, "CIRCLE cancels");
    gfx_frame_end(true);
}

/* ---- map input ------------------------------------------------------------ */

static void zoom_step(int d) {
    int nz = g_zoom + d;
    if (nz < MIN_ZOOM || nz > MAX_ZOOM) return;
    g_zoom = nz;
    g_zoom_anim = d > 0 ? 0.5f : 2.0f;
}

static void pan_screen(float dx, float dy) {
    /* screen delta to world delta, undoing the rotation */
    float c = cosf(-g_rot), s = sinf(-g_rot);
    float wx = (dx * c - dy * s) / g_zoom_anim, wy = (dx * s + dy * c) / g_zoom_anim;
    double cwx, cwy;
    map_center_world(&cwx, &cwy);
    world_to_geo(cwx + wx, cwy + wy, g_zoom, &g_lat, &g_lon);
    g_follow = false;
}

static void update_camera(void) {
    /* ease the zoom scale back to 1 */
    g_zoom_anim += (1.0f - g_zoom_anim) * 0.35f;
    if (fabsf(g_zoom_anim - 1.0f) < 0.01f) g_zoom_anim = 1.0f;

    if (g_follow) {
        double la, lo;
        if (gps_get_predicted_position(&la, &lo)) { g_lat = la; g_lon = lo; }
    }
    float target = 0;
    if (g_follow && g_heading_up && g_speedo.has_heading) target = -g_speedo.heading_deg * (float)M_PI / 180.0f;
    float d = target - g_rot;
    while (d > (float)M_PI) d -= 2 * (float)M_PI;
    while (d < -(float)M_PI) d += 2 * (float)M_PI;
    g_rot += d * 0.15f;
    if (fabsf(g_rot) < 0.002f && target == 0) g_rot = 0;
}

static void open_navigate(void) { g_screen = SCR_NAVIGATE; g_sel = 0; g_scroll = 0; }

static void update_map_input(void) {
    float sp = 0.06f;
    if (g_ax || g_ay) pan_screen(g_ax * sp, g_ay * sp);
    if (g_held & PSP_CTRL_UP) pan_screen(0, -6);
    if (g_held & PSP_CTRL_DOWN) pan_screen(0, 6);
    if (g_held & PSP_CTRL_LEFT) pan_screen(-6, 0);
    if (g_held & PSP_CTRL_RIGHT) pan_screen(6, 0);
    if (pressed(PSP_CTRL_RTRIGGER)) zoom_step(+1);
    if (pressed(PSP_CTRL_LTRIGGER)) zoom_step(-1);
    if (pressed(PSP_CTRL_SQUARE)) follow_gps();
    if (pressed(PSP_CTRL_TRIANGLE)) { g_screen = SCR_MENU; g_sel = 0; g_scroll = 0; }
    if (pressed(PSP_CTRL_START)) open_navigate();
    if (pressed(PSP_CTRL_SELECT)) { g_screen = SCR_RETRO; navi_retro_reset(); }
    if (pressed(PSP_CTRL_CIRCLE) && nav_is_active()) speak_repeat();
    if (pressed(PSP_CTRL_CROSS)) {
        g_place.lat = g_lat;
        g_place.lon = g_lon;
        snprintf(g_place.name, sizeof g_place.name, "%.5f, %.5f", g_lat, g_lon);
        g_place_named = false;
        g_screen = SCR_PLACE;
        g_sel = 0;
        g_scroll = 0;
    }
}

/* ---- menu ----------------------------------------------------------------- */

enum { M_NAVIGATE, M_ROUTE, M_SPEEDO, M_RETRO, M_PAIR, M_NIGHT, M_ORIENT, M_MARK, M_SETTINGS, M_ABOUT, M_EXIT, M_COUNT };

static void menu_row(int row, char *l, size_t ln, char *v, size_t vn) {
    switch (row) {
        case M_NAVIGATE: snprintf(l, ln, "Navigate to..."); break;
        case M_ROUTE: snprintf(l, ln, nav_is_active() ? "Route overview" : "-No route"); break;
        case M_SPEEDO: snprintf(l, ln, "Speedometer"); break;
        case M_RETRO: snprintf(l, ln, "Navi view"); break;
        case M_PAIR: snprintf(l, ln, "Phone GPS link"); break;
        case M_NIGHT: snprintf(l, ln, "Night colours"); snprintf(v, vn, "%s", g_night ? "On" : "Off"); break;
        case M_ORIENT: snprintf(l, ln, "Map turns with car"); snprintf(v, vn, "%s", g_heading_up ? "On" : "Off"); break;
        case M_MARK: snprintf(l, ln, gps_has_fix() ? "Mark hazard here" : "-Mark hazard (needs GPS)"); break;
        case M_SETTINGS: snprintf(l, ln, "Settings"); break;
        case M_ABOUT: snprintf(l, ln, "About"); break;
        case M_EXIT: snprintf(l, ln, "Exit"); break;
    }
}

static void update_menu(void) {
    if (pressed(PSP_CTRL_UP)) g_sel = (g_sel + M_COUNT - 1) % M_COUNT;
    if (pressed(PSP_CTRL_DOWN)) g_sel = (g_sel + 1) % M_COUNT;
    if (pressed(PSP_CTRL_CIRCLE) || pressed(PSP_CTRL_TRIANGLE)) { g_screen = SCR_MAP; return; }
    bool lr = pressed(PSP_CTRL_LEFT) || pressed(PSP_CTRL_RIGHT);
    if (!pressed(PSP_CTRL_CROSS) && !lr) return;
    switch (g_sel) {
        case M_NAVIGATE: if (!lr) open_navigate(); break;
        case M_ROUTE: if (!lr && nav_is_active()) { g_screen = SCR_ROUTE; g_sel = 0; g_scroll = 0; } break;
        case M_SPEEDO: if (!lr) g_screen = SCR_SPEEDO; break;
        case M_RETRO: if (!lr) { g_screen = SCR_RETRO; navi_retro_reset(); } break;
        case M_PAIR: if (!lr) g_screen = SCR_PAIR; break;
        case M_NIGHT: g_night = !g_night; save_settings(); break;
        case M_ORIENT: g_heading_up = !g_heading_up; save_settings(); break;
        case M_MARK: {
            double la, lo;
            if (!lr && gps_get_position(&la, &lo) && alerts_app_mark(la, lo, g_speedo.heading_deg, g_speedo.has_heading)) {
                g_marked_ms = osGetTime();
                set_status("Hazard marked");
                g_screen = SCR_MAP;
            }
            break;
        }
        case M_SETTINGS: if (!lr) { g_screen = SCR_SETTINGS; g_sel = 0; g_scroll = 0; } break;
        case M_ABOUT: if (!lr) { g_screen = SCR_ABOUT; g_about_page = 0; } break;
        case M_EXIT: if (!lr) g_exit = true; break;
    }
}

static void draw_menu(void) {
    draw_map_screen();
    draw_panel(W - 230, 0, 230, H - 18, "Menu");
    draw_list(W - 230, 28, 230, H - 18 - 30, M_COUNT, g_sel, &g_scroll, menu_row);
    draw_hints("CROSS select   LEFT/RIGHT change   CIRCLE close");
}

/* ---- navigate: search, favourites, recents -------------------------------- */

static int nav_row_count(void) { return 1 + g_favorite_count + g_recent_count + (nav_is_active() ? 1 : 0); }

static void navigate_row(int row, char *l, size_t ln, char *v, size_t vn) {
    if (nav_is_active()) {
        if (row == 0) { snprintf(l, ln, "End the current route"); return; }
        row--;
    }
    if (row == 0) { snprintf(l, ln, "Search for an address or place..."); return; }
    row--;
    if (row < g_favorite_count) { snprintf(l, ln, "%s", g_favorites[row].name); snprintf(v, vn, "Favourite"); return; }
    row -= g_favorite_count;
    if (row < g_recent_count) { snprintf(l, ln, "%s", g_recents[row].name); snprintf(v, vn, "Recent"); }
}

static void do_search(void) {
    char q[128];
    if (!app_osk("Where to?", "", q, sizeof q)) return;
    if (psp_net_poll() != PSPNET_CONNECTED) { set_status("Search needs Wi-Fi"); return; }
    int n = geocode(q);
    if (n < 0) { set_status("Search failed, check Wi-Fi"); return; }
    if (n == 0) { set_status("Nothing found"); return; }
    g_result_count = n;
    g_screen = SCR_RESULTS;
    g_sel = 0;
    g_scroll = 0;
}

static void update_navigate(void) {
    int n = nav_row_count();
    if (pressed(PSP_CTRL_UP)) g_sel = (g_sel + n - 1) % n;
    if (pressed(PSP_CTRL_DOWN)) g_sel = (g_sel + 1) % n;
    if (pressed(PSP_CTRL_CIRCLE)) { g_screen = SCR_MAP; return; }
    int row = g_sel;
    if (nav_is_active()) {
        if (row == 0) {
            if (pressed(PSP_CTRL_CROSS)) { nav_stop(); set_status("Route ended"); g_screen = SCR_MAP; }
            return;
        }
        row--;
    }
    if (row == 0) { if (pressed(PSP_CTRL_CROSS)) do_search(); return; }
    row--;
    if (row < g_favorite_count) {
        if (pressed(PSP_CTRL_CROSS)) { Place p = g_favorites[row]; start_route_to(&p); }
        if (pressed(PSP_CTRL_TRIANGLE)) { g_lat = g_favorites[row].lat; g_lon = g_favorites[row].lon; g_follow = false; g_screen = SCR_MAP; }
        if (pressed(PSP_CTRL_SQUARE)) {
            for (int i = row; i < g_favorite_count - 1; i++) g_favorites[i] = g_favorites[i + 1];
            g_favorite_count--;
            favorites_save();
            set_status("Favourite removed");
            if (g_sel >= nav_row_count()) g_sel = nav_row_count() - 1;
        }
        return;
    }
    row -= g_favorite_count;
    if (row < g_recent_count) {
        if (pressed(PSP_CTRL_CROSS)) { Place p = g_recents[row]; start_route_to(&p); }
        if (pressed(PSP_CTRL_TRIANGLE)) { g_lat = g_recents[row].lat; g_lon = g_recents[row].lon; g_follow = false; g_screen = SCR_MAP; }
        if (pressed(PSP_CTRL_SQUARE)) {
            place_list_add(g_favorites, &g_favorite_count, MAX_FAVORITES, g_recents[row].name, g_recents[row].lat, g_recents[row].lon);
            favorites_save();
            set_status("Saved to favourites");
        }
    }
}

static void draw_navigate(void) {
    draw_map_screen();
    draw_panel(20, 10, W - 40, H - 30, "Navigate");
    draw_list(20, 38, W - 40, H - 30 - 30, nav_row_count(), g_sel, &g_scroll, navigate_row);
    draw_hints("CROSS go   TRIANGLE show on map   SQUARE save / remove favourite   CIRCLE back");
}

static void results_row(int row, char *l, size_t ln, char *v, size_t vn) {
    snprintf(l, ln, "%s", g_results[row].name);
    double la = g_lat, lo = g_lon;
    if (gps_has_fix()) gps_get_position(&la, &lo);
    char d[24];
    format_distance(d, sizeof d, (float)speedo_distance_m(la, lo, g_results[row].lat, g_results[row].lon));
    snprintf(v, vn, "%s", d);
}

static void update_results(void) {
    if (pressed(PSP_CTRL_UP)) g_sel = (g_sel + g_result_count - 1) % g_result_count;
    if (pressed(PSP_CTRL_DOWN)) g_sel = (g_sel + 1) % g_result_count;
    if (pressed(PSP_CTRL_CIRCLE)) { g_screen = SCR_NAVIGATE; g_sel = 0; return; }
    Place *p = &g_results[g_sel];
    if (pressed(PSP_CTRL_CROSS)) { Place c = *p; start_route_to(&c); }
    if (pressed(PSP_CTRL_TRIANGLE)) { g_lat = p->lat; g_lon = p->lon; g_zoom = 16; g_follow = false; g_screen = SCR_MAP; }
    if (pressed(PSP_CTRL_SQUARE)) {
        place_list_add(g_favorites, &g_favorite_count, MAX_FAVORITES, p->name, p->lat, p->lon);
        favorites_save();
        set_status("Saved to favourites");
    }
}

static void draw_results(void) {
    draw_map_screen();
    draw_panel(20, 10, W - 40, H - 30, "Results");
    draw_list(20, 38, W - 40, H - 30 - 30, g_result_count, g_sel, &g_scroll, results_row);
    draw_hints("CROSS navigate   TRIANGLE show on map   SQUARE save favourite   CIRCLE back");
}

/* ---- place under the cross -------------------------------------------------- */

enum { P_NAVIGATE, P_IDENTIFY, P_SAVE, P_COUNT };

static void place_row(int row, char *l, size_t ln, char *v, size_t vn) {
    (void)v; (void)vn;
    if (row == P_NAVIGATE) snprintf(l, ln, "Navigate here");
    if (row == P_IDENTIFY) snprintf(l, ln, "What's here?");
    if (row == P_SAVE) snprintf(l, ln, "Save as favourite");
}

static void update_place(void) {
    if (pressed(PSP_CTRL_UP)) g_sel = (g_sel + P_COUNT - 1) % P_COUNT;
    if (pressed(PSP_CTRL_DOWN)) g_sel = (g_sel + 1) % P_COUNT;
    if (pressed(PSP_CTRL_CIRCLE)) { g_screen = SCR_MAP; return; }
    if (!pressed(PSP_CTRL_CROSS)) return;
    if (g_sel == P_NAVIGATE) { Place p = g_place; start_route_to(&p); }
    else if (g_sel == P_IDENTIFY) {
        if (psp_net_poll() != PSPNET_CONNECTED) { set_status("Needs Wi-Fi"); return; }
        char name[96];
        if (reverse_geocode(g_place.lat, g_place.lon, name, sizeof name)) {
            snprintf(g_place.name, sizeof g_place.name, "%s", name);
            g_place_named = true;
        } else set_status("Nothing found here");
    } else if (g_sel == P_SAVE) {
        char name[96];
        if (app_osk("Name this place", g_place_named ? g_place.name : "", name, sizeof name)) {
            place_list_add(g_favorites, &g_favorite_count, MAX_FAVORITES, name, g_place.lat, g_place.lon);
            favorites_save();
            set_status("Saved to favourites");
            g_screen = SCR_MAP;
        }
    }
}

static void draw_place(void) {
    draw_map_screen();
    float x = 40, y = H - 18 - 128, w = W - 80;
    draw_panel(x, y, w, 128, NULL);
    gfx_clip((int)x, (int)y, (int)w, 30);
    text(x + 10, y + 5, 15, C_ACCENT, 0, g_place.name);
    gfx_clip_reset();
    draw_list(x, y + 30, w, 96, P_COUNT, g_sel, &g_scroll, place_row);
    draw_hints("CROSS choose   CIRCLE back");
}

/* ---- route overview ------------------------------------------------------- */

static void route_row(int row, char *l, size_t ln, char *v, size_t vn) {
    const Route *r = nav_route();
    if (row == 0) { snprintf(l, ln, "End route"); return; }
    int s = nav_state()->next_step + row - 1;
    if (s >= r->step_count) return;
    snprintf(l, ln, "%s", r->steps[s].text);
    float d = r->along_m[r->steps[s].first_point] - nav_state()->progress_m;
    char ds[24];
    format_distance(ds, sizeof ds, d);
    snprintf(v, vn, "%s", ds);
}

static int route_rows(void) {
    if (!nav_is_active()) return 1;
    return 1 + nav_route()->step_count - nav_state()->next_step;
}

static void update_route(void) {
    if (!nav_is_active()) { g_screen = SCR_MAP; return; }
    int n = route_rows();
    if (pressed(PSP_CTRL_UP)) g_sel = (g_sel + n - 1) % n;
    if (pressed(PSP_CTRL_DOWN)) g_sel = (g_sel + 1) % n;
    if (pressed(PSP_CTRL_CIRCLE)) { g_screen = SCR_MAP; return; }
    if (pressed(PSP_CTRL_CROSS) && g_sel == 0) { nav_stop(); set_status("Route ended"); g_screen = SCR_MAP; }
}

static void draw_route_screen(void) {
    draw_map_screen();
    if (!nav_is_active()) return;
    char title[160], rem[24], eta[16], right[64];
    format_distance(rem, sizeof rem, nav_state()->remaining_m);
    format_eta(eta, sizeof eta, nav_state()->remaining_s);
    snprintf(right, sizeof right, "%s, arrive %s", rem, eta);
    snprintf(title, sizeof title, "To %s", nav_destination());
    draw_panel(20, 10, W - 40, H - 30, NULL);
    gfx_rect(20, 10, W - 40, 26, C_PANEL2);
    float rw = text(W - 30, 14, 15, C_ACCENT, GFX_ALIGN_RIGHT, right);
    gfx_clip(20, 10, (int)(W - 40 - rw - 24), 26);   /* the name gives way to distance and time */
    text(30, 13, 17, C_WHITE, 0, title);
    gfx_clip_reset();
    draw_list(20, 38, W - 40, H - 30 - 30, route_rows(), g_sel, &g_scroll, route_row);
    draw_hints("CROSS on End route stops it   CIRCLE back");
}

/* ---- settings ------------------------------------------------------------- */

enum { S_GPS_MODE, S_GPS_RESTART, S_PHONE_ADDR, S_WIFI_PROFILE, S_WIFI_CONNECT, S_WIFI_DIALOG,
       S_VOICE, S_VOICE_TEST, S_ALERTS, S_ALERTS_FETCH, S_SMOOTH, S_SPEED_WIDGET, S_DISK_CACHE, S_CLEAR_CACHE, S_CPU, S_COUNT };

static void settings_row(int row, char *l, size_t ln, char *v, size_t vn) {
    static const char *voices[] = { "Off", "English", "Japanese" };
    static const char *smooth[] = { "Off", "Light", "Strong" };
    switch (row) {
        case S_GPS_MODE: snprintf(l, ln, "GPS source"); snprintf(v, vn, "%s", gps_mode_name(g_gps_mode)); break;
        case S_GPS_RESTART: snprintf(l, ln, "Restart GPS link"); break;
        case S_PHONE_ADDR: {
            snprintf(l, ln, "Phone app address");
            const char *h = gps_get_nmea_host();
            if (h && h[0]) snprintf(v, vn, "%s:%d", h, gps_get_nmea_port());
            else snprintf(v, vn, "Gateway:%d", gps_get_nmea_port());
            break;
        }
        case S_WIFI_PROFILE: snprintf(l, ln, "Wi-Fi connection number"); snprintf(v, vn, "%d", g_wifi_profile); break;
        case S_WIFI_CONNECT: snprintf(l, ln, psp_net_poll() == PSPNET_CONNECTED ? "Disconnect Wi-Fi" : "Connect Wi-Fi"); snprintf(v, vn, "%s", psp_net_status_text()); break;
        case S_WIFI_DIALOG: snprintf(l, ln, "Choose a network (system dialog)..."); break;
        case S_VOICE: snprintf(l, ln, "Voice guidance"); snprintf(v, vn, "%s%s", voices[g_voice_lang], g_voice_lang && !voice_available((VoiceLang)g_voice_lang) ? " (pack missing)" : ""); break;
        case S_VOICE_TEST: snprintf(l, ln, "Test the voice"); break;
        case S_ALERTS: snprintf(l, ln, "Speed camera alerts"); snprintf(v, vn, "%s", g_alerts_on ? "On" : "Off"); break;
        case S_ALERTS_FETCH: snprintf(l, ln, "Download alerts around here"); snprintf(v, vn, "%s", alerts_app_status()); break;
        case S_SMOOTH: snprintf(l, ln, "Speedometer smoothing"); snprintf(v, vn, "%s", smooth[g_smoothing]); break;
        case S_SPEED_WIDGET: snprintf(l, ln, "Speedometer on map"); snprintf(v, vn, "%s", g_speed_widget ? "On" : "Off"); break;
        case S_DISK_CACHE: snprintf(l, ln, "Keep map tiles on storage"); snprintf(v, vn, "%s", g_disk_cache ? "On" : "Off"); break;
        case S_CLEAR_CACHE: snprintf(l, ln, "Clear tile cache"); break;
        case S_CPU: snprintf(l, ln, "CPU speed"); snprintf(v, vn, "%s", g_cpu_333 ? "333 MHz" : "222 MHz"); break;
    }
}

static void apply_cpu(void) {
    if (g_cpu_333) scePowerSetClockFrequency(333, 333, 166);
    else scePowerSetClockFrequency(222, 222, 111);
}

static void write_phone_address(const char *addr) {
    /* gps.cfg is the 3DS file: "host:port" on a line of its own */
    ensure_dirs();
    FILE *f = fopen(GPS_CFG_FILE, "w");
    if (!f) return;
    fprintf(f, "# Phone NMEA server (GPS2IP, gpsdRelay). Written by the PSP app.\n%s\n", addr);
    fclose(f);
}

static void update_settings(void) {
    if (pressed(PSP_CTRL_UP)) g_sel = (g_sel + S_COUNT - 1) % S_COUNT;
    if (pressed(PSP_CTRL_DOWN)) g_sel = (g_sel + 1) % S_COUNT;
    if (pressed(PSP_CTRL_CIRCLE)) { save_settings(); g_screen = SCR_MAP; return; }
    int dir = pressed(PSP_CTRL_RIGHT) ? 1 : pressed(PSP_CTRL_LEFT) ? -1 : 0;
    bool ok = pressed(PSP_CTRL_CROSS);
    if (!dir && !ok) return;
    if (!dir) dir = 1;
    switch (g_sel) {
        case S_GPS_MODE:
            g_gps_mode = (GpsMode)((g_gps_mode + GPSMODE_COUNT + dir) % GPSMODE_COUNT);
            gps_restart();
            save_settings();
            break;
        case S_GPS_RESTART: if (ok) { gps_restart(); set_status("GPS link restarted"); } break;
        case S_PHONE_ADDR:
            if (ok) {
                char addr[64];
                if (app_osk("Phone address, e.g. 192.168.1.20:11123", "", addr, sizeof addr)) {
                    write_phone_address(addr);
                    gps_restart();
                    set_status("Phone address saved");
                }
            }
            break;
        case S_WIFI_PROFILE:
            g_wifi_profile += dir;
            if (g_wifi_profile < 1) g_wifi_profile = 10;
            if (g_wifi_profile > 10) g_wifi_profile = 1;
            save_settings();
            break;
        case S_WIFI_CONNECT:
            if (ok) {
                if (psp_net_poll() == PSPNET_CONNECTED) psp_net_disconnect();
                else psp_net_connect(g_wifi_profile);
            }
            break;
        case S_WIFI_DIALOG: if (ok) { psp_net_disconnect(); psp_net_dialog(draw_map_screen); } break;
        case S_VOICE:
            g_voice_lang = (g_voice_lang + 3 + dir) % 3;
            voice_set_language((VoiceLang)g_voice_lang);
            nav_guidance_reset(&g_guide);
            save_settings();
            break;
        case S_VOICE_TEST:
            if (ok && g_voice_lang != VOICE_LANG_OFF) {
                VoiceUtterance u;
                if (voice_compose_start((VoiceLang)g_voice_lang, local_hour(), &u)) speak(&u, VOICE_PRIO_NORMAL);
            } else if (ok) set_status("Choose a voice first");
            break;
        case S_ALERTS: g_alerts_on = !g_alerts_on; apply_alerts_setting(); save_settings(); break;
        case S_ALERTS_FETCH:
            if (ok) {
                if (psp_net_poll() != PSPNET_CONNECTED) set_status("Needs Wi-Fi");
                else if (alerts_app_fetch_area(g_lat, g_lon, 25.0f)) set_status("Downloading alerts...");
            }
            break;
        case S_SMOOTH:
            g_smoothing = (g_smoothing + 3 + dir) % 3;
            speedo_set_smoothing(&g_speedo, g_smoothing);
            save_settings();
            break;
        case S_SPEED_WIDGET: g_speed_widget = !g_speed_widget; save_settings(); break;
        case S_DISK_CACHE: g_disk_cache = !g_disk_cache; network_set_disk_cache_enabled(g_disk_cache); save_settings(); break;
        case S_CLEAR_CACHE: if (ok) { network_clear_disk_tile_cache(); tiles_flush(); set_status("Tile cache cleared"); } break;
        case S_CPU: g_cpu_333 = !g_cpu_333; apply_cpu(); save_settings(); break;
    }
}

static void draw_settings(void) {
    draw_map_screen();
    draw_panel(20, 10, W - 40, H - 30, "Settings");
    draw_list(20, 38, W - 40, H - 30 - 30, S_COUNT, g_sel, &g_scroll, settings_row);
    draw_hints("LEFT/RIGHT change   CROSS select   CIRCLE save and close");
}

/* ---- speedometer and navi view (3DS layouts, scaled to fit) ---------------- */

/* Places a 3DS layout of w x h on the PSP screen, as large as it fits, centred. */
static void begin_3ds_layout(float w, float h, float top_reserved) {
    float avail_h = H - top_reserved;
    float s = fminf(W / w, avail_h / h);
    gfx_push();
    gfx_translate((W - w * s) / 2, top_reserved + (avail_h - h * s) / 2);
    gfx_scale(s, s);
}

static void update_speedo(void) {
    if (pressed(PSP_CTRL_CIRCLE)) { g_screen = SCR_MAP; return; }
    if (pressed(PSP_CTRL_SELECT)) { g_screen = SCR_MAP; return; }
    if (pressed(PSP_CTRL_SQUARE)) { speedo_reset_trip(&g_speedo); set_status("Trip reset"); }
    if (pressed(PSP_CTRL_TRIANGLE)) { g_smoothing = (g_smoothing + 1) % 3; speedo_set_smoothing(&g_speedo, g_smoothing); save_settings(); }
}

static void draw_speedo(void) {
    begin_3ds_layout(400, 240, 0);
    speedo_ui_draw_top(&g_speedo, false);
    gfx_pop();
    if (g_alerts_on) alerts_ui_draw_limit_sign(alerts_app_result(), false, W - 34, 34, 24);
    draw_toast();
    draw_hints("SQUARE reset trip   TRIANGLE smoothing   CIRCLE map");
}

static void update_retro(float dt) {
    bool routed = nav_is_active();
    const NavState *nav = nav_state();
    float target = g_speedo.has_heading ? g_speedo.heading_deg : g_retro_heading;
    if (routed && nav->on_route) target = route_segment_bearing(nav_route(), nav->segment);
    float d = target - g_retro_heading;
    while (d > 180) d -= 360;
    while (d < -180) d += 360;
    g_retro_heading += d * fminf(1.0f, dt * 4.0f);
    memset(&g_navi, 0, sizeof g_navi);
    g_navi.route = routed ? nav_route() : NULL;
    g_navi.nav = routed ? nav : NULL;
    g_navi.lat = g_lat;
    g_navi.speed_mps = g_speedo.speed_mps;
    g_navi.has_speed = g_speedo.signal == SPEEDO_SIGNAL_OK;
    g_navi.heading_deg = g_speedo.heading_deg;
    g_navi.has_heading = g_speedo.has_heading;
    g_navi.zoom = g_zoom;
    g_navi.night = g_night;
    g_navi.japanese_labels = false;   /* the PSP font has no Japanese */
    g_navi.clock_minutes = navi_retro_clock_minutes();
    bool speaking = g_voice_lang != VOICE_LANG_OFF && voice_available((VoiceLang)g_voice_lang);
    if (navi_retro_tick(&g_navi, dt) != ROUTE_PROMPT_NONE && !speaking) beep_play(BEEP_BUMP);
}

static void update_retro_input(void) {
    if (pressed(PSP_CTRL_CIRCLE)) { g_screen = SCR_MAP; return; }
    if (pressed(PSP_CTRL_SELECT)) { g_screen = SCR_SPEEDO; return; }
    if (pressed(PSP_CTRL_SQUARE)) g_retro_bottom = !g_retro_bottom;
    if (pressed(PSP_CTRL_START)) open_navigate();
    if (pressed(PSP_CTRL_TRIANGLE)) { g_screen = SCR_MENU; g_sel = 0; }
    if (pressed(PSP_CTRL_RTRIGGER)) zoom_step(+1);
    if (pressed(PSP_CTRL_LTRIGGER)) zoom_step(-1);
}

/* The 3DS shows the navi panel over its bird's-eye map; here it goes over the tile
 * map, turned to the direction of travel, around the car. */
static void draw_retro_map(void) {
    double la = g_lat, lo = g_lon;
    bool have = gps_get_predicted_position(&la, &lo);
    double sl = g_lat, sn = g_lon;
    float sr = g_rot;
    bool sf = g_follow;
    if (have) { g_lat = la; g_lon = lo; }
    g_rot = -g_retro_heading * (float)M_PI / 180.0f;
    g_follow = true;
    g_view_cy_override = H * 0.66f;
    draw_map_layer();
    g_view_cy_override = 0;
    g_lat = sl; g_lon = sn; g_rot = sr; g_follow = sf;
}

static void draw_retro(void) {
    if (!g_retro_bottom) draw_retro_map();
    if (g_retro_bottom) {
        begin_3ds_layout(320, 240, 0);
        navi_retro_draw_bottom(&g_navi);
    } else {
        begin_3ds_layout(400, 240, 0);
        navi_retro_draw_top(&g_navi);
    }
    gfx_pop();
    if (g_alerts_on) alerts_ui_draw_banner(alerts_app_result(), false, W - 236 - 6, H - 18 - 48);
    draw_toast();
    draw_hints(g_retro_bottom ? "SQUARE junction view   SELECT speedometer   CIRCLE map"
                              : "SQUARE turn list   SELECT speedometer   START navigate   CIRCLE map");
}

/* ---- phone GPS link ------------------------------------------------------- */

static void draw_pair(void);

static void update_pair(void) {
    if (pressed(PSP_CTRL_CIRCLE)) { g_screen = SCR_MAP; return; }
    if (pressed(PSP_CTRL_CROSS)) {
        if (psp_net_poll() != PSPNET_CONNECTED) psp_net_connect(g_wifi_profile);
        else gps_restart();
    }
    /* The PSP's own network screen: lets the owner pick the hotspot, and shows the
     * firmware's own error text when it can't connect. */
    if (pressed(PSP_CTRL_TRIANGLE)) {
        psp_net_disconnect();
        if (psp_net_dialog(draw_pair)) gps_restart();
    }
}

static void draw_pair(void) {
    gfx_rect(0, 0, W, H, GFX_RGBA(16, 20, 28, 255));
    text(16, 8, 20, C_WHITE, 0, "Phone GPS link");
    bool up = psp_net_poll() == PSPNET_CONNECTED;
    char url[64] = "";
    if (up) gps_get_server_url(url, sizeof url);
    if (up && url[0] && strcmp(url, g_qr_text) != 0) {
        snprintf(g_qr_text, sizeof g_qr_text, "%s", url);
        if (!qr_encode(url, (int)strlen(url), g_qr, &g_qr_size)) g_qr_size = 0;
    }
    float y = 40;
    if (!up) {
        PspNetState ns = psp_net_poll();
        text(16, y, 15, C_WHITE, 0, ns == PSPNET_CONNECTING ? "Connecting to Wi-Fi..." : "Wi-Fi is not connected.");
        text(16, y + 22, 15, ns == PSPNET_FAILED ? GFX_RGBA(240, 120, 100, 255) : C_ACCENT, 0, psp_net_status_text());
        char prof[96];
        snprintf(prof, sizeof prof, "Uses saved connection %d (Settings > Wi-Fi connection number).", g_wifi_profile);
        text(16, y + 50, 14, C_DIM, 0, prof);
        text(16, y + 70, 14, C_DIM, 0, "CROSS tries again. TRIANGLE opens the PSP's own network screen,");
        text(16, y + 88, 14, C_DIM, 0, "which shows the PSP's error message if it still can't connect.");
        text(16, y + 116, 14, C_DIM, 0, "Use your phone's hotspot on 2.4 GHz with WPA2 (not WPA3),");
        text(16, y + 134, 14, C_DIM, 0, "so the phone and the PSP share a network.");
    } else {
        float qs = 0;
        if (url[0] && g_qr_size > 0) {
            float cell = floorf(150.0f / (g_qr_size + 8));
            qs = cell * (g_qr_size + 8);
            float qx = W - qs - 16, qy = 40;
            gfx_rect(qx, qy, qs, qs, C_WHITE);
            for (int r = 0; r < g_qr_size; r++)
                for (int c = 0; c < g_qr_size; c++)
                    if (g_qr[r * g_qr_size + c]) gfx_rect(qx + (c + 4) * cell, qy + (r + 4) * cell, cell, cell, C_BLACK);
        }
        float tw = W - qs - 40;
        gfx_clip(0, 0, (int)(tw + 16), H);
        text(16, y, 16, C_ACCENT, 0, "Phone browser:");
        text(16, y + 20, 15, C_WHITE, 0, url[0] ? url : "(starting...)");
        text(16, y + 40, 13, C_DIM, 0, "Scan the code, accept the certificate warning once,");
        text(16, y + 56, 13, C_DIM, 0, "and keep the page open while driving.");
        char line[96];
        const char *h = gps_get_nmea_host();
        snprintf(line, sizeof line, "%s:%d", h && h[0] ? h : "gateway", gps_get_nmea_port());
        text(16, y + 84, 16, C_ACCENT, 0, "Phone app (GPS2IP, gpsdRelay):");
        text(16, y + 104, 15, C_WHITE, 0, line);
        text(16, y + 124, 13, C_DIM, 0, "Start the NMEA server on the phone. Change the");
        text(16, y + 140, 13, C_DIM, 0, "address in Settings if it isn't the gateway.");
        gfx_clip_reset();
    }
    GpsStatus gs;
    gps_get_status(&gs);
    text(16, H - 44, 15, C_WHITE, 0, g_sim_on ? "Simulated drive" : gs.text);
    draw_hints("CROSS connect / restart   TRIANGLE choose network   CIRCLE back");
}

/* ---- about ---------------------------------------------------------------- */

extern unsigned char _binary_about_txt_start[];
extern unsigned char _binary_about_txt_end[];
#define ABOUT_MAX_LINES 200
static char *g_about_lines[ABOUT_MAX_LINES];
static int g_about_n = 0;

static void about_layout(void) {
    if (g_about_n) return;
    size_t len = (size_t)(_binary_about_txt_end - _binary_about_txt_start);
    char *src = malloc(len + 1);
    if (!src) return;
    size_t o = 0;
    for (size_t i = 0; i < len; i++) if (_binary_about_txt_start[i] != '\r') src[o++] = (char)_binary_about_txt_start[i];
    src[o] = 0;
    const float maxw = W - 40;
    char *p = src;
    while (*p && g_about_n < ABOUT_MAX_LINES) {
        char *nl = strchr(p, '\n');
        size_t para = nl ? (size_t)(nl - p) : strlen(p);
        if (para == 0) { g_about_lines[g_about_n++] = strdup(""); p += 1; continue; }
        size_t start = 0;
        while (start < para && g_about_n < ABOUT_MAX_LINES) {
            size_t best = para - start, last_space = 0;
            char buf[256];
            for (size_t k = 1; k <= para - start && k < sizeof buf; k++) {
                memcpy(buf, p + start, k);
                buf[k] = 0;
                if (p[start + k - 1] == ' ') last_space = k;
                if (gfx_text_width(14, buf) > maxw) { best = last_space ? last_space : k - 1; break; }
            }
            if (best >= sizeof buf) best = sizeof buf - 1;
            memcpy(buf, p + start, best);
            buf[best] = 0;
            g_about_lines[g_about_n++] = strdup(buf);
            start += best;
            while (start < para && p[start] == ' ') start++;
        }
        p += para + (nl ? 1 : 0);
    }
    free(src);
}

static void update_about(void) {
    if (pressed(PSP_CTRL_CIRCLE)) { g_screen = SCR_MAP; return; }
    int per = (H - 60) / 17;
    int pages = (g_about_n + per - 1) / per + 1;
    if (pressed(PSP_CTRL_RIGHT) || pressed(PSP_CTRL_DOWN) || pressed(PSP_CTRL_CROSS)) if (g_about_page < pages - 1) g_about_page++;
    if (pressed(PSP_CTRL_LEFT) || pressed(PSP_CTRL_UP)) if (g_about_page > 0) g_about_page--;
}

static void draw_about(void) {
    about_layout();
    gfx_rect(0, 0, W, H, GFX_RGBA(16, 20, 28, 255));
    int per = (H - 60) / 17;
    int pages = (g_about_n + per - 1) / per + 1;
    char t[64];
    snprintf(t, sizeof t, "About   %d / %d", g_about_page + 1, pages);
    text(20, 8, 18, C_WHITE, 0, t);
    if (g_about_page < pages - 1) {
        for (int i = 0; i < per; i++) {
            int k = g_about_page * per + i;
            if (k >= g_about_n) break;
            text(20, 36 + i * 17, 14, GFX_RGBA(220, 225, 232, 255), 0, g_about_lines[k]);
        }
    } else {
        static const char *credits[] = {
            APP_NAME " " APP_VERSION ", " APP_TAGLINE,
            "",
            "Map data \xC2\xA9 OpenStreetMap contributors (ODbL)",
            "Routing: OSRM (Project OSRM demo server)",
            "Search: Nominatim",
            "Font: Roboto Condensed, Apache License 2.0",
            "Libraries: libcurl, mbedTLS, FreeType, zlib, stb_image, pspsdk",
            "Portions \xC2\xA9 The FreeType Project (www.freetype.org)",
            "Based on 3DS Maps by Oldhimaster1 (MIT licence)",
        };
        for (size_t i = 0; i < sizeof credits / sizeof credits[0]; i++)
            text(20, 38 + i * 18, 14, i == 0 ? C_ACCENT : C_WHITE, 0, credits[i]);
    }
    draw_hints("LEFT/RIGHT page   CIRCLE back");
}

/* ---- main ----------------------------------------------------------------- */

static int exit_callback(int a, int b, void *c) { (void)a; (void)b; (void)c; g_exit = true; return 0; }
static int callback_thread(SceSize a, void *b) {
    (void)a; (void)b;
    int cb = sceKernelCreateCallback("exit_cb", exit_callback, NULL);
    sceKernelRegisterExitCallback(cb);
    sceKernelSleepThreadCB();
    return 0;
}

int main(int argc, char **argv) {
    size_t heap_room = tiles_measure_heap();   /* before any other thread exists */
    {
        SceUID th = sceKernelCreateThread("cb_thread", callback_thread, 0x11, 0xFA0, 0, NULL);
        if (th >= 0) sceKernelStartThread(th, 0, NULL);
    }
    ctru_shim_set_app_dir(argc > 0 ? argv[0] : NULL);
    const char *migrated = ctru_shim_migrate_data();
    ctru_shim_init_timezone();
    ensure_dirs();
    log_init();
    log_write("[PSP] start, eboot %s, free %u KB, largest block %u KB, heap room %u KB\n",
              argc > 0 ? argv[0] : "?", (unsigned)(sceKernelTotalFreeMemSize() / 1024),
              (unsigned)(sceKernelMaxFreeMemSize() / 1024), (unsigned)(heap_room / 1024));
    log_write("[PSP] %s %s, data folder %s\n", APP_NAME, APP_VERSION, migrated);

    sceCtrlSetSamplingCycle(0);
    sceCtrlSetSamplingMode(PSP_CTRL_MODE_ANALOG);

    if (!gfx_init()) log_write("[PSP] gfx_init failed (font)\n");

    /* first frame straight away, so the screen isn't blank while the network loads */
    gfx_frame_begin(GFX_RGBA(10, 12, 16, 255));
    text(W / 2, H / 2 - 12, 22, C_WHITE, GFX_ALIGN_CENTER, APP_NAME);
    text(W / 2, H / 2 + 16, 14, C_DIM, GFX_ALIGN_CENTER, "Starting...");
    gfx_frame_end(true);

    AppSettings st;
    app_settings_defaults(&st);
    app_settings_load(SETTINGS_FILE, &st);
    psp_cfg_load();
    g_night = st.night_mode;
    g_heading_up = st.heading_up;
    g_alerts_on = st.alerts_on;
    g_voice_lang = st.voice_lang;
    g_smoothing = st.speedo_smoothing;
    if (st.lat != 0 || st.lon != 0) { g_lat = st.lat; g_lon = st.lon; }
    if (st.zoom >= MIN_ZOOM && st.zoom <= MAX_ZOOM) g_zoom = st.zoom;
    apply_cpu();

    psp_net_init();
    network_init();
    network_set_disk_cache_enabled(g_disk_cache);
    tiles_init();
    psp_net_connect(g_wifi_profile);

    favorites_load();
    nav_module_init();
    speedo_init(&g_speedo);
    speedo_set_smoothing(&g_speedo, g_smoothing);
    beep_init();
    voice_init();
    voice_set_language((VoiceLang)g_voice_lang);
    nav_guidance_reset(&g_guide);
    gps_set_source_mode(gps_mode_to_source(g_gps_mode));
    gps_allow_network_scan(false);
    alerts_app_init();
    alerts_app_set_auto_update(false);
    apply_alerts_setting();
    if (g_gps_mode == GPSMODE_SIM) gps_restart();
    g_settings_saved_ms = osGetTime();

#ifdef EMU_TEST
    {
        char b[160];
        g_script = fopen(ctru_path(APP_DIR "/psp_test.txt", b, sizeof b), "r");
        log_write("[TEST] script %s\n", g_script ? "loaded" : "missing");
    }
#endif

    u64 last = osGetTime();
    while (!g_exit) {
#ifdef EMU_TEST
        script_step();
#endif
        u64 now = osGetTime();
        float dt = (now - last) / 1000.0f;
        if (dt > 0.25f) dt = 0.25f;
        last = now;

        read_input();
        {
            static bool was_up = false;
            bool up = psp_net_poll() == PSPNET_CONNECTED;
            is_connected();   /* network.c caches the Wi-Fi state here; tile downloads wait for it */
            if (up && !was_up) {
                tiles_retry_failed();
                /* Wi-Fi came back after a drop: the phone link's sockets belonged to the
                 * old connection, and the PSP may have a new address. Start it afresh. */
                if (g_gps_started && g_gps_mode != GPSMODE_SIM) {
                    log_write("[GPS] Wi-Fi back, restarting the phone link\n");
                    gps_restart();
                }
            }
            was_up = up;
        }
        gps_update();
        poll_gps_and_nav();
        update_camera();
        /* While guiding, no buttons get pressed for minutes (the Go may be closed on a
         * mount): keep the system's backlight-off and auto-sleep timers from firing. */
        {
            static u64 last_tick = 0;
            if (nav_is_active() && now - last_tick >= 1000) {
                scePowerTick(PSP_POWER_TICK_ALL);
                last_tick = now;
            }
        }

        /* Breadcrumbs for crashes on hardware: the log is flushed per line, so its last
         * lines say what the app was doing. */
        {
            static int presses;
            static u64 next_hb;
            if (g_down && presses < 40) {
                presses++;
                log_write("[INPUT] buttons %08x on screen %d\n", (unsigned)g_down, (int)g_screen);
            }
            if (now >= next_hb) {
                next_hb = now + 10000;
                log_write("[HB] free %u KB, largest %u KB, screen %d, tiles %d\n",
                          (unsigned)(sceKernelTotalFreeMemSize() / 1024),
                          (unsigned)(sceKernelMaxFreeMemSize() / 1024), (int)g_screen, tiles_cached());
            }
        }
        switch (g_screen) {
            case SCR_MAP: update_map_input(); break;
            case SCR_MENU: update_menu(); break;
            case SCR_NAVIGATE: update_navigate(); break;
            case SCR_RESULTS: update_results(); break;
            case SCR_PLACE: update_place(); break;
            case SCR_ROUTE: update_route(); break;
            case SCR_SETTINGS: update_settings(); break;
            case SCR_SPEEDO: update_speedo(); break;
            case SCR_RETRO: update_retro_input(); break;
            case SCR_PAIR: update_pair(); break;
            case SCR_ABOUT: update_about(); break;
        }
        update_retro(dt);
        if (g_exit) break;

        gfx_frame_begin(g_night ? GFX_RGBA(20, 22, 30, 255) : GFX_RGBA(226, 222, 214, 255));
        switch (g_screen) {
            case SCR_MAP: draw_map_screen(); break;
            case SCR_MENU: draw_menu(); break;
            case SCR_NAVIGATE: draw_navigate(); break;
            case SCR_RESULTS: draw_results(); break;
            case SCR_PLACE: draw_place(); break;
            case SCR_ROUTE: draw_route_screen(); break;
            case SCR_SETTINGS: draw_settings(); break;
            case SCR_SPEEDO: draw_speedo(); break;
            case SCR_RETRO: draw_retro(); break;
            case SCR_PAIR: draw_pair(); break;
            case SCR_ABOUT: draw_about(); break;
        }
        gfx_frame_end(true);
#ifdef EMU_TEST
        script_after_frame();
#endif
    }

    save_settings();
    log_write("[PSP] exiting\n");
    alerts_app_exit();
    voice_shutdown();
    beep_exit();
    nav_module_cleanup();
    gps_cleanup();
    tiles_shutdown();
    network_cleanup();
    psp_net_shutdown();
    log_write("log ended\n");
    log_close();
    gfx_shutdown();
    sceKernelExitGame();
    return 0;
}
