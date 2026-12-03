/*
 * tiles.c  --  Tile cache and drawing for the PSP port. See tiles.h.
 *
 * The cache is a fixed table of entries. The main thread owns allocation and
 * eviction; a worker only fills an entry it was handed (LOADING) and then marks it
 * READY or FAILED under the lock. An entry is never evicted while LOADING.
 * Requests go on a small stack so the newest (what the user looks at now) loads
 * first; a request nobody has drawn for a while is dropped by the worker.
 */
#include "tiles.h"
#include "gfx.h"
#include "network.h"
#include "logging.h"
#include "stb_image_all.h"

#include <3ds.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define MAX_TILES     72            /* 72 x 128 KB of RGB565 = 9 MB */
#define QUEUE_MAX     24
#define WORKERS       2
#define RETRY_MS      8000
#define STALE_FRAMES  45            /* a request not drawn for this long is dropped */
#define FALLBACK_UP   5

typedef enum { T_EMPTY = 0, T_LOADING, T_READY, T_FAILED } TState;

typedef struct {
    int      z, x, y;
    uint8_t  src;
    volatile uint8_t state;
    uint32_t used;        /* frame last drawn or requested */
    uint64_t failed_ms;
    GfxTex   tex;
} Tile;

static Tile g_tiles[MAX_TILES];
static int g_queue[QUEUE_MAX];      /* entry indices, top is the newest */
static int g_qn = 0;
static LightLock g_lock;
static LightEvent g_wake;
static Thread g_workers[WORKERS];
static volatile bool g_stop = false;
static uint32_t g_frame = 1;
static volatile int g_loading = 0;
static int g_limit = MAX_TILES;     /* entries in use: fewer when memory is short */

/* ---- projection ---------------------------------------------------------- */

void geo_to_world(double lat, double lon, int zoom, double *wx, double *wy) {
    if (lat > 85.0511) lat = 85.0511;
    if (lat < -85.0511) lat = -85.0511;
    double n = (double)(1u << zoom) * TILE_PX;
    double lr = lat * M_PI / 180.0;
    *wx = (lon + 180.0) / 360.0 * n;
    *wy = (1.0 - asinh(tan(lr)) / M_PI) / 2.0 * n;
}

void world_to_geo(double wx, double wy, int zoom, double *lat, double *lon) {
    double n = (double)(1u << zoom) * TILE_PX;
    *lon = wx / n * 360.0 - 180.0;
    *lat = atan(sinh(M_PI * (1.0 - 2.0 * wy / n))) * 180.0 / M_PI;
}

/* ---- workers ------------------------------------------------------------- */

static bool decode_into(Tile *t, const uint8_t *buf, uint32_t size) {
    int w = 0, h = 0, ch = 0;
    unsigned char *rgba = stbi_load_from_memory(buf, (int)size, &w, &h, &ch, 4);
    if (!rgba) return false;
    GfxTex tex;
    bool ok = gfx_tex_from_rgba(&tex, rgba, w, h, GFX_TEX_5650);
    stbi_image_free(rgba);
    if (!ok) return false;
    t->tex = tex;
    return true;
}

static void worker(void *arg) {
    int id = (int)(intptr_t)arg;
    void *curl = network_alloc_tile_curl();
    while (!g_stop) {
        int idx = -1;
        LightLock_Lock(&g_lock);
        while (g_qn > 0 && idx < 0) {
            int cand = g_queue[--g_qn];
            Tile *t = &g_tiles[cand];
            if (t->state != T_LOADING) continue;
            if (g_frame - t->used > STALE_FRAMES) { t->state = T_EMPTY; g_loading--; continue; }
            idx = cand;
        }
        LightLock_Unlock(&g_lock);
        if (idx < 0) {
            LightEvent_Wait(&g_wake);
            continue;
        }
        Tile *t = &g_tiles[idx];
        u8 *data = NULL;
        u32 size = 0;
        log_trace("[TILES] w%d get %d/%d/%d\n", id, t->z, t->x, t->y);
        bool ok = download_tile_with_curl((TileSource)t->src, t->x, t->y, t->z, curl, &data, &size);
        log_trace("[TILES] w%d got %d bytes ok=%d\n", id, (int)size, ok);
        GfxTex tex = {0};
        bool decoded = false;
        if (ok && data) {
            Tile tmp = *t;
            decoded = decode_into(&tmp, data, size);
            tex = tmp.tex;
        }
        if (data) free(data);
        LightLock_Lock(&g_lock);
        if (decoded) {
            t->tex = tex;
            t->state = T_READY;
        } else {
            t->state = T_FAILED;
            t->failed_ms = osGetTime();
        }
        g_loading--;
        LightLock_Unlock(&g_lock);
        (void)id;
    }
    network_free_tile_curl(curl);
}

static size_t g_heap_room = 0;

/* Room left in the heap, measured once at start by moving the break forward and back.
 * Call before any other thread starts. */
size_t tiles_measure_heap(void) {
    size_t lo = 0, hi = (size_t)64 << 20;
    while (hi - lo > (256u << 10)) {
        size_t mid = ((lo + hi) / 2) & ~(size_t)0xFFF;
        void *p = sbrk((intptr_t)mid);
        if (p != (void *)-1) { sbrk(-(intptr_t)mid); lo = mid; }
        else hi = mid;
    }
    g_heap_room = lo;
    return lo;
}

bool tiles_init(void) {
    /* Each tile is 128 KB. Keep 6 MB of heap for everything else (route, alerts,
     * clips, network buffers), and at least 20 tiles: a turned screen needs about 12. */
    long n = ((long)g_heap_room - 6L * 1024 * 1024) / (128L * 1024);
    g_limit = n > MAX_TILES ? MAX_TILES : n < 20 ? 20 : (int)n;
    log_write("[TILES] heap room %u KB, cache %d tiles\n", (unsigned)(g_heap_room / 1024), g_limit);
    LightLock_Init(&g_lock);
    LightEvent_Init(&g_wake, RESET_ONESHOT);
    g_stop = false;
    for (int i = 0; i < WORKERS; i++) {
        g_workers[i] = threadCreate(worker, (void *)(intptr_t)i, 256 * 1024, 0x31, -2, false);
    }
    return true;
}

void tiles_shutdown(void) {
    g_stop = true;
    for (int i = 0; i < WORKERS; i++) {
        LightEvent_Signal(&g_wake);
    }
    for (int i = 0; i < WORKERS; i++) {
        if (g_workers[i]) {
            LightEvent_Signal(&g_wake);
            threadJoin(g_workers[i], 3000000000ULL);
            threadFree(g_workers[i]);
            g_workers[i] = NULL;
        }
    }
    tiles_flush();
}

void tiles_flush(void) {
    LightLock_Lock(&g_lock);
    for (int i = 0; i < MAX_TILES; i++) {
        Tile *t = &g_tiles[i];
        if (t->state == T_LOADING) { t->used = 0; continue; }   /* the worker finishes it */
        if (t->tex.data) gfx_tex_free(&t->tex);
        t->state = T_EMPTY;
    }
    LightLock_Unlock(&g_lock);
}

int tiles_loading(void) { return g_loading; }

int tiles_cached(void) {
    int n = 0;
    for (int i = 0; i < MAX_TILES; i++) if (g_tiles[i].state == T_READY) n++;
    return n;
}

/* ---- lookup -------------------------------------------------------------- */

static Tile *find(int src, int z, int x, int y) {
    for (int i = 0; i < MAX_TILES; i++) {
        Tile *t = &g_tiles[i];
        if (t->state != T_EMPTY && t->z == z && t->x == x && t->y == y && t->src == src) return t;
    }
    return NULL;
}

/* Called with the lock held. */
static Tile *alloc_entry(void) {
    Tile *best = NULL;
    for (int i = 0; i < g_limit; i++) {
        Tile *t = &g_tiles[i];
        if (t->state == T_EMPTY) return t;
        if (t->state == T_LOADING) continue;
        if (t->used == g_frame) continue;
        if (!best || t->used < best->used) best = t;
    }
    if (best && best->tex.data) gfx_tex_free(&best->tex);
    if (best) best->state = T_EMPTY;
    return best;
}

static void request(int src, int z, int x, int y) {
    LightLock_Lock(&g_lock);
    Tile *t = alloc_entry();
    if (t) {
        t->src = (uint8_t)src;
        t->z = z; t->x = x; t->y = y;
        t->used = g_frame;
        t->state = T_LOADING;
        g_loading++;
        if (g_qn == QUEUE_MAX) {
            /* full: drop the oldest request */
            Tile *old = &g_tiles[g_queue[0]];
            if (old->state == T_LOADING) { old->state = T_EMPTY; g_loading--; }
            memmove(g_queue, g_queue + 1, sizeof(int) * (QUEUE_MAX - 1));
            g_qn--;
        }
        g_queue[g_qn++] = (int)(t - g_tiles);
    }
    LightLock_Unlock(&g_lock);
    if (t) LightEvent_Signal(&g_wake);
}

/* ---- drawing ------------------------------------------------------------- */

void tiles_draw(double cwx, double cwy, int zoom, float scale, float rot,
                float view_cx, float view_cy, int x, int y, int w, int h, bool night) {
    g_frame++;
    int src = (int)network_get_tile_source();
    int n = 1 << zoom;
    uint64_t now = osGetTime();
    uint32_t tint = night ? GFX_RGBA(120, 125, 160, 255) : GFX_RGBA(255, 255, 255, 255);

    /* Area to cover, in world pixels around the centre: the screen's half
     * diagonal when rotated, else the exact half extents. */
    float hx, hy;
    if (rot != 0.0f) {
        float fx = fmaxf(view_cx - x, x + w - view_cx);
        float fy = fmaxf(view_cy - y, y + h - view_cy);
        hx = hy = sqrtf(fx * fx + fy * fy) / scale;
    } else {
        hx = fmaxf(view_cx - x, x + w - view_cx) / scale;
        hy = fmaxf(view_cy - y, y + h - view_cy) / scale;
    }
    int tx0 = (int)floor((cwx - hx) / TILE_PX), tx1 = (int)floor((cwx + hx) / TILE_PX);
    int ty0 = (int)floor((cwy - hy) / TILE_PX), ty1 = (int)floor((cwy + hy) / TILE_PX);
    if (ty0 < 0) ty0 = 0;
    if (ty1 > n - 1) ty1 = n - 1;

    gfx_clip(x, y, w, h);
    gfx_push();
    gfx_translate(view_cx, view_cy);
    if (rot != 0.0f) gfx_rotate(rot);
    gfx_scale(scale, scale);

    /* Nearest tiles first, so they win the request queue. */
    int cx = (int)floor(cwx / TILE_PX), cy = (int)floor(cwy / TILE_PX);
    int maxr = 0;
    {
        int a = cx - tx0, b = tx1 - cx, c = cy - ty0, d = ty1 - cy;
        maxr = a; if (b > maxr) maxr = b; if (c > maxr) maxr = c; if (d > maxr) maxr = d;
    }
    for (int r = maxr; r >= 0; r--) {   /* draw outer rings first; requests later stack newer = nearer */
        for (int ty = cy - r; ty <= cy + r; ty++) {
            for (int tx = cx - r; tx <= cx + r; tx++) {
                if (abs(tx - cx) != r && abs(ty - cy) != r) continue;
                if (tx < tx0 || tx > tx1 || ty < ty0 || ty > ty1) continue;
                int wx = ((tx % n) + n) % n;
                float sx = (float)((double)tx * TILE_PX - cwx);
                float sy = (float)((double)ty * TILE_PX - cwy);
                Tile *t = find(src, zoom, wx, ty);
                if (t) t->used = g_frame;
                if (t && t->state == T_READY) {
                    gfx_tex_draw(&t->tex, sx, sy, TILE_PX, TILE_PX, 0, 0, t->tex.w, t->tex.h, tint);
                    continue;
                }
                /* stand-in: the nearest decoded ancestor, scaled up */
                bool drawn = false;
                for (int up = 1; up <= FALLBACK_UP && zoom - up >= 0 && !drawn; up++) {
                    int px = wx >> up, py = ty >> up;
                    Tile *p = find(src, zoom - up, px, py);
                    if (p && p->state == T_READY) {
                        p->used = g_frame;
                        int span = 1 << up;
                        float sub = (float)TILE_PX / span;
                        float u0 = (wx - (px << up)) * sub, v0 = (ty - (py << up)) * sub;
                        gfx_tex_draw(&p->tex, sx, sy, TILE_PX, TILE_PX, u0, v0, u0 + sub, v0 + sub, tint);
                        drawn = true;
                    }
                }
                if (!drawn) {
                    uint32_t bg = night ? GFX_RGBA(30, 34, 44, 255) : GFX_RGBA(226, 222, 214, 255);
                    gfx_rect(sx, sy, TILE_PX, TILE_PX, bg);
                }
                if (!t) {
                    request(src, zoom, wx, ty);
                } else if (t->state == T_FAILED && now - t->failed_ms > RETRY_MS) {
                    LightLock_Lock(&g_lock);
                    if (t->state == T_FAILED) {
                        t->state = T_LOADING;
                        t->used = g_frame;
                        g_loading++;
                        if (g_qn < QUEUE_MAX) g_queue[g_qn++] = (int)(t - g_tiles);
                        else { t->state = T_FAILED; g_loading--; }
                    }
                    LightLock_Unlock(&g_lock);
                    LightEvent_Signal(&g_wake);
                }
            }
        }
    }
    gfx_pop();
    gfx_clip_reset();
}

void tiles_retry_failed(void) {
    LightLock_Lock(&g_lock);
    for (int i = 0; i < MAX_TILES; i++) {
        if (g_tiles[i].state == T_FAILED) g_tiles[i].state = T_EMPTY;
    }
    LightLock_Unlock(&g_lock);
}
