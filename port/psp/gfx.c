/*
 * gfx.c  --  2D renderer for the PSP port. See gfx.h.
 *
 * Everything is drawn as coloured or textured triangles in 3D mode with an
 * orthographic projection, so the GE's guard band is about 1800 px around the
 * screen. Lines and polylines are clipped on the CPU first, since a route segment
 * can run far off screen at high zoom.
 *
 * Vertices are gathered in a staging batch and copied into the display list when
 * the state changes (texture on/off, another texture, a new scissor) or the frame
 * ends, so a frame is a few dozen draw calls rather than thousands.
 */
#include "gfx.h"

#include <pspkernel.h>
#include <pspdisplay.h>
#include <pspgu.h>
#include <pspgum.h>
#include <malloc.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <ft2build.h>
#include FT_FREETYPE_H

#define BUF_W   512
#define FB_SIZE (BUF_W * GFX_H * 4)

static unsigned int __attribute__((aligned(64))) g_list[384 * 1024];   /* 1.5 MB display list */
static void *g_draw_buf = (void *)0;
static void *g_shown_buf = (void *)FB_SIZE;
static uint32_t g_frames = 0;
static bool g_in_frame = false;

/* ---- transform ----------------------------------------------------------- */

typedef struct { float a, b, c, d, tx, ty; } Mat;   /* x' = a x + c y + tx, y' = b x + d y + ty */
#define MAT_STACK 16
static Mat g_m = {1, 0, 0, 1, 0, 0};
static Mat g_stack[MAT_STACK];
static int g_sp = 0;
static bool g_m_identity = true;

static void mat_update_flag(void) {
    g_m_identity = g_m.a == 1 && g_m.b == 0 && g_m.c == 0 && g_m.d == 1 && g_m.tx == 0 && g_m.ty == 0;
}

void gfx_push(void) { if (g_sp < MAT_STACK) g_stack[g_sp++] = g_m; }
void gfx_pop(void) { if (g_sp > 0) g_m = g_stack[--g_sp]; mat_update_flag(); }
void gfx_identity(void) { g_m = (Mat){1, 0, 0, 1, 0, 0}; g_m_identity = true; }

void gfx_translate(float x, float y) {
    g_m.tx += g_m.a * x + g_m.c * y;
    g_m.ty += g_m.b * x + g_m.d * y;
    mat_update_flag();
}

void gfx_rotate(float r) {
    float cs = cosf(r), sn = sinf(r);
    Mat m = g_m;
    g_m.a = m.a * cs + m.c * sn;
    g_m.b = m.b * cs + m.d * sn;
    g_m.c = -m.a * sn + m.c * cs;
    g_m.d = -m.b * sn + m.d * cs;
    mat_update_flag();
}

void gfx_scale(float sx, float sy) {
    g_m.a *= sx; g_m.b *= sx;
    g_m.c *= sy; g_m.d *= sy;
    mat_update_flag();
}

void gfx_transform_point(float x, float y, float *ox, float *oy) {
    *ox = g_m.a * x + g_m.c * y + g_m.tx;
    *oy = g_m.b * x + g_m.d * y + g_m.ty;
}

static inline void xf(float x, float y, float *ox, float *oy) {
    if (g_m_identity) { *ox = x; *oy = y; return; }
    *ox = g_m.a * x + g_m.c * y + g_m.tx;
    *oy = g_m.b * x + g_m.d * y + g_m.ty;
}

static float mat_scale(void) {
    return sqrtf(fabsf(g_m.a * g_m.d - g_m.b * g_m.c));
}

/* ---- batching ------------------------------------------------------------ */

typedef struct { float u, v; uint32_t c; float x, y, z; } TV;   /* textured */
typedef struct { uint32_t c; float x, y, z; } CV;               /* colour only */

#define BATCH_MAX 6144
static TV g_tv[BATCH_MAX];
static CV g_cv[BATCH_MAX];
static int g_tn = 0, g_cn = 0;
static int g_mode = 0;              /* 0 colour, 1 textured */
static const void *g_bound = NULL;  /* texture data currently set on the GE */
static bool g_tex_enabled = false;

static uint32_t __attribute__((aligned(16))) g_font_clut[256];

static void flush(void) {
    if (g_cn > 0) {
        if (g_tex_enabled) { sceGuDisable(GU_TEXTURE_2D); g_tex_enabled = false; }
        size_t sz = (size_t)g_cn * sizeof(CV);
        CV *v = (CV *)sceGuGetMemory(sz);
        memcpy(v, g_cv, sz);
        sceKernelDcacheWritebackRange(v, sz);
        sceGuDrawArray(GU_TRIANGLES, GU_COLOR_8888 | GU_VERTEX_32BITF | GU_TRANSFORM_3D, g_cn, 0, v);
        g_cn = 0;
    }
    if (g_tn > 0) {
        if (!g_tex_enabled) { sceGuEnable(GU_TEXTURE_2D); g_tex_enabled = true; }
        size_t sz = (size_t)g_tn * sizeof(TV);
        TV *v = (TV *)sceGuGetMemory(sz);
        memcpy(v, g_tv, sz);
        sceKernelDcacheWritebackRange(v, sz);
        sceGuDrawArray(GU_TRIANGLES, GU_TEXTURE_32BITF | GU_COLOR_8888 | GU_VERTEX_32BITF | GU_TRANSFORM_3D, g_tn, 0, v);
        g_tn = 0;
    }
}

static void use_colour(int verts) {
    if (g_mode != 0) { flush(); g_mode = 0; }
    if (g_cn + verts > BATCH_MAX) flush();
}

/* psm: GU_PSM_*; clut: only for T8 */
static int g_bound_filter = GU_LINEAR;
static void use_texture_f(const void *data, int psm, int tw, int th, int verts, int filter);
static void use_texture(const void *data, int psm, int tw, int th, int verts) {
    use_texture_f(data, psm, tw, th, verts, GU_LINEAR);
}
static void use_texture_f(const void *data, int psm, int tw, int th, int verts, int filter) {
    if (g_mode != 1 || g_bound != data || g_bound_filter != filter) {
        flush();
        g_mode = 1;
        if (g_bound != data || g_bound_filter != filter) {
            if (psm == GU_PSM_T8) {
                sceGuClutMode(GU_PSM_8888, 0, 0xff, 0);
                sceGuClutLoad(256 / 8, g_font_clut);
            }
            sceGuTexMode(psm, 0, 0, 0);
            sceGuTexImage(0, tw, th, tw, data);
            sceGuTexFunc(GU_TFX_MODULATE, GU_TCC_RGBA);
            sceGuTexFilter(filter, filter);
            sceGuTexWrap(GU_CLAMP, GU_CLAMP);
            sceGuTexFlush();
            g_bound = data;
            g_bound_filter = filter;
        }
    }
    if (g_tn + verts > BATCH_MAX) flush();
}

static inline void cv(float x, float y, uint32_t c) {
    CV *v = &g_cv[g_cn++];
    v->c = c; v->x = x; v->y = y; v->z = 0;
}

static inline void tv(float x, float y, float u, float vv, uint32_t c) {
    TV *v = &g_tv[g_tn++];
    v->u = u; v->v = vv; v->c = c; v->x = x; v->y = y; v->z = 0;
}

/* screen-space triangle, already transformed */
static void tri_s(float x0, float y0, uint32_t c0, float x1, float y1, uint32_t c1, float x2, float y2, uint32_t c2) {
    if (!g_in_frame) return;
    use_colour(3);
    cv(x0, y0, c0); cv(x1, y1, c1); cv(x2, y2, c2);
}

static void quad_s(float x0, float y0, uint32_t c0, float x1, float y1, uint32_t c1,
                   float x2, float y2, uint32_t c2, float x3, float y3, uint32_t c3) {
    /* corners in order around the quad */
    if (!g_in_frame) return;
    use_colour(6);
    cv(x0, y0, c0); cv(x1, y1, c1); cv(x2, y2, c2);
    cv(x0, y0, c0); cv(x2, y2, c2); cv(x3, y3, c3);
}

/* ---- setup and frames ---------------------------------------------------- */

static bool font_init(void);
static void font_frame_begin(void);

bool gfx_init(void) {
    for (int i = 0; i < 256; i++) g_font_clut[i] = ((uint32_t)i << 24) | 0x00FFFFFFu;
    sceKernelDcacheWritebackRange(g_font_clut, sizeof(g_font_clut));

    sceGuInit();
    sceGuStart(GU_DIRECT, g_list);
    sceGuDrawBuffer(GU_PSM_8888, g_draw_buf, BUF_W);
    sceGuDispBuffer(GFX_W, GFX_H, g_shown_buf, BUF_W);
    sceGuDepthBuffer((void *)(FB_SIZE * 2), BUF_W);
    sceGuOffset(2048 - GFX_W / 2, 2048 - GFX_H / 2);
    sceGuViewport(2048, 2048, GFX_W, GFX_H);
    sceGuDepthRange(65535, 0);
    sceGuScissor(0, 0, GFX_W, GFX_H);
    sceGuEnable(GU_SCISSOR_TEST);
    sceGuDisable(GU_DEPTH_TEST);
    sceGuDisable(GU_CULL_FACE);
    sceGuEnable(GU_CLIP_PLANES);
    sceGuShadeModel(GU_SMOOTH);
    sceGuEnable(GU_BLEND);
    sceGuBlendFunc(GU_ADD, GU_SRC_ALPHA, GU_ONE_MINUS_SRC_ALPHA, 0, 0);
    sceGuTexScale(1.0f, 1.0f);
    sceGuTexOffset(0.0f, 0.0f);
    sceGuFinish();
    sceGuSync(0, 0);
    sceDisplayWaitVblankStart();
    sceGuDisplay(GU_TRUE);
    return font_init();
}

void gfx_shutdown(void) {
    sceGuTerm();
}

void gfx_frame_begin(uint32_t clear) {
    font_frame_begin();
    sceGuStart(GU_DIRECT, g_list);
    g_in_frame = true;
    g_bound = NULL;
    g_tex_enabled = false;
    g_mode = 0;
    g_cn = g_tn = 0;
    sceGuDisable(GU_TEXTURE_2D);
    sceGumMatrixMode(GU_PROJECTION);
    sceGumLoadIdentity();
    sceGumOrtho(0, GFX_W, GFX_H, 0, -1, 1);
    sceGumMatrixMode(GU_VIEW);
    sceGumLoadIdentity();
    sceGumMatrixMode(GU_MODEL);
    sceGumLoadIdentity();
    sceGumUpdateMatrix();
    sceGuScissor(0, 0, GFX_W, GFX_H);
    sceGuClearColor(clear);
    sceGuClear(GU_COLOR_BUFFER_BIT);
    gfx_identity();
    g_sp = 0;
}

void gfx_frame_end(bool vsync) {
    gfx_frame_end_hook(vsync, NULL);
}

void gfx_frame_end_hook(bool vsync, void (*between)(void)) {
    flush();
    sceGuFinish();
    sceGuSync(0, 0);
    g_in_frame = false;
    if (between) between();   /* system dialogs draw over the finished frame here */
    if (vsync) sceDisplayWaitVblankStart();
    g_shown_buf = g_draw_buf;
    g_draw_buf = sceGuSwapBuffers();
    g_frames++;
}

uint32_t gfx_frame_count(void) { return g_frames; }

void gfx_clip(int x, int y, int w, int h) {
    flush();
    int x1 = x + w, y1 = y + h;
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x1 > GFX_W) x1 = GFX_W;
    if (y1 > GFX_H) y1 = GFX_H;
    if (x1 <= x) x1 = x + 1;
    if (y1 <= y) y1 = y + 1;
    sceGuScissor(x, y, x1 - x, y1 - y);   /* this pspsdk takes width and height */
}

void gfx_clip_reset(void) {
    flush();
    sceGuScissor(0, 0, GFX_W, GFX_H);
}

/* ---- shapes -------------------------------------------------------------- */

void gfx_rect(float x, float y, float w, float h, uint32_t c) {
    gfx_rect4(x, y, w, h, c, c, c, c);
}

void gfx_rect4(float x, float y, float w, float h, uint32_t c_tl, uint32_t c_tr, uint32_t c_bl, uint32_t c_br) {
    float x0, y0, x1, y1, x2, y2, x3, y3;
    xf(x, y, &x0, &y0);
    xf(x + w, y, &x1, &y1);
    xf(x + w, y + h, &x2, &y2);
    xf(x, y + h, &x3, &y3);
    quad_s(x0, y0, c_tl, x1, y1, c_tr, x2, y2, c_br, x3, y3, c_bl);
}

void gfx_rect_outline(float x, float y, float w, float h, float t, uint32_t c) {
    gfx_rect(x, y, w, t, c);
    gfx_rect(x, y + h - t, w, t, c);
    gfx_rect(x, y + t, t, h - 2 * t, c);
    gfx_rect(x + w - t, y + t, t, h - 2 * t, c);
}

void gfx_tri(float x0, float y0, uint32_t c0, float x1, float y1, uint32_t c1, float x2, float y2, uint32_t c2) {
    float a, b, c, d, e, f;
    xf(x0, y0, &a, &b);
    xf(x1, y1, &c, &d);
    xf(x2, y2, &e, &f);
    tri_s(a, b, c0, c, d, c1, e, f, c2);
}

static int circle_segments(float r) {
    int n = (int)(r * 1.2f);
    if (n < 12) n = 12;
    if (n > 48) n = 48;
    return n;
}

static void circle_s(float cx, float cy, float r, uint32_t c) {
    int n = circle_segments(r);
    float px = cx + r, py = cy;
    for (int i = 1; i <= n; i++) {
        float a = (float)i * 6.2831853f / (float)n;
        float nx = cx + r * cosf(a), ny = cy + r * sinf(a);
        tri_s(cx, cy, c, px, py, c, nx, ny, c);
        px = nx; py = ny;
    }
}

void gfx_circle(float cx, float cy, float r, uint32_t c) {
    float sx, sy;
    xf(cx, cy, &sx, &sy);
    circle_s(sx, sy, r * mat_scale(), c);
}

void gfx_ring(float cx, float cy, float r, float t, uint32_t c) {
    float sx, sy;
    xf(cx, cy, &sx, &sy);
    float s = mat_scale();
    float ro = r * s, ri = (r - t) * s;
    if (ri < 0) ri = 0;
    int n = circle_segments(ro);
    for (int i = 0; i < n; i++) {
        float a0 = (float)i * 6.2831853f / (float)n, a1 = (float)(i + 1) * 6.2831853f / (float)n;
        float c0 = cosf(a0), s0 = sinf(a0), c1 = cosf(a1), s1 = sinf(a1);
        quad_s(sx + ro * c0, sy + ro * s0, c, sx + ro * c1, sy + ro * s1, c,
               sx + ri * c1, sy + ri * s1, c, sx + ri * c0, sy + ri * s0, c);
    }
}

/* Liang-Barsky clip of a segment to [-m, W+m] x [-m, H+m]. */
static bool clip_seg(float *x0, float *y0, float *x1, float *y1, float m) {
    float xmin = -m, ymin = -m, xmax = GFX_W + m, ymax = GFX_H + m;
    float dx = *x1 - *x0, dy = *y1 - *y0;
    float t0 = 0, t1 = 1;
    float p[4] = { -dx, dx, -dy, dy };
    float q[4] = { *x0 - xmin, xmax - *x0, *y0 - ymin, ymax - *y0 };
    for (int i = 0; i < 4; i++) {
        if (p[i] == 0) {
            if (q[i] < 0) return false;
        } else {
            float t = q[i] / p[i];
            if (p[i] < 0) { if (t > t1) return false; if (t > t0) t0 = t; }
            else { if (t < t0) return false; if (t < t1) t1 = t; }
        }
    }
    float nx0 = *x0 + t0 * dx, ny0 = *y0 + t0 * dy;
    float nx1 = *x0 + t1 * dx, ny1 = *y0 + t1 * dy;
    *x0 = nx0; *y0 = ny0; *x1 = nx1; *y1 = ny1;
    return true;
}

static void line_s(float x0, float y0, float x1, float y1, float th, uint32_t c0, uint32_t c1) {
    if (!clip_seg(&x0, &y0, &x1, &y1, 64.0f)) return;
    float dx = x1 - x0, dy = y1 - y0;
    float len = sqrtf(dx * dx + dy * dy);
    if (len < 0.001f) return;
    float nx = -dy / len * th * 0.5f, ny = dx / len * th * 0.5f;
    quad_s(x0 + nx, y0 + ny, c0, x1 + nx, y1 + ny, c1, x1 - nx, y1 - ny, c1, x0 - nx, y0 - ny, c0);
}

void gfx_line(float x0, float y0, float x1, float y1, float thickness, uint32_t c0, uint32_t c1) {
    float a, b, c, d;
    xf(x0, y0, &a, &b);
    xf(x1, y1, &c, &d);
    line_s(a, b, c, d, thickness * mat_scale(), c0, c1);
}

void gfx_polyline(const float *xy, int count, float thickness, uint32_t c) {
    if (count < 2) return;
    float th = thickness * mat_scale();
    float r = th * 0.5f;
    float px, py;
    xf(xy[0], xy[1], &px, &py);
    bool have_prev = false;
    for (int i = 1; i < count; i++) {
        float x, y;
        xf(xy[i * 2], xy[i * 2 + 1], &x, &y);
        float dx = x - px, dy = y - py;
        if (dx * dx + dy * dy < 4.0f && i != count - 1) continue;   /* under 2 px: merge */
        float a = px, b = py, cc = x, d = y;
        if (clip_seg(&a, &b, &cc, &d, 64.0f)) {
            line_s(a, b, cc, d, th, c, c);
            /* round join at the start of the segment if it is on screen */
            if (have_prev && px > -r && px < GFX_W + r && py > -r && py < GFX_H + r && r >= 1.5f) {
                circle_s(px, py, r, c);
            }
        }
        have_prev = true;
        px = x; py = y;
    }
}

/* ---- textures ------------------------------------------------------------ */

static int pow2(int v) {
    int p = 8;
    while (p < v) p <<= 1;
    return p;
}

bool gfx_tex_from_rgba(GfxTex *t, const uint8_t *rgba, int w, int h, GfxTexFormat fmt) {
    memset(t, 0, sizeof(*t));
    if (w <= 0 || h <= 0 || w > 512 || h > 512) return false;
    int tw = pow2(w), th = pow2(h);
    int bpp = fmt == GFX_TEX_8888 ? 4 : 2;
    size_t size = (size_t)tw * th * bpp;
    void *data = memalign(16, size);
    if (!data) return false;
    if (fmt == GFX_TEX_8888) {
        uint32_t *d = (uint32_t *)data;
        for (int y = 0; y < h; y++) {
            memcpy(d + (size_t)y * tw, rgba + (size_t)y * w * 4, (size_t)w * 4);
            if (tw > w) memset(d + (size_t)y * tw + w, 0, (size_t)(tw - w) * 4);
        }
        if (th > h) memset(d + (size_t)h * tw, 0, (size_t)(th - h) * tw * 4);
    } else {
        uint16_t *d = (uint16_t *)data;
        for (int y = 0; y < h; y++) {
            const uint8_t *s = rgba + (size_t)y * w * 4;
            uint16_t *row = d + (size_t)y * tw;
            for (int x = 0; x < w; x++, s += 4) {
                row[x] = (uint16_t)((s[0] >> 3) | ((s[1] >> 2) << 5) | ((s[2] >> 3) << 11));
            }
            for (int x = w; x < tw; x++) row[x] = 0;
        }
        if (th > h) memset(d + (size_t)h * tw, 0, (size_t)(th - h) * tw * 2);
    }
    sceKernelDcacheWritebackRange(data, size);
    t->data = data;
    t->w = (uint16_t)w; t->h = (uint16_t)h;
    t->tw = (uint16_t)tw; t->th = (uint16_t)th;
    t->fmt = (uint8_t)fmt;
    return true;
}

void gfx_tex_free(GfxTex *t) {
    if (t->data) {
        if (g_bound == t->data) g_bound = NULL;
        free(t->data);
    }
    memset(t, 0, sizeof(*t));
}

bool gfx_tex_alloc_565(GfxTex *t, int w, int h) {
    memset(t, 0, sizeof(*t));
    if (w <= 0 || h <= 0 || w > 512 || h > 512) return false;
    int tw = pow2(w), th = pow2(h);
    size_t size = (size_t)tw * th * 2;
    void *data = memalign(16, size);
    if (!data) return false;
    memset(data, 0, size);
    sceKernelDcacheWritebackRange(data, size);
    t->data = data;
    t->w = (uint16_t)w; t->h = (uint16_t)h;
    t->tw = (uint16_t)tw; t->th = (uint16_t)th;
    t->fmt = GFX_TEX_5650;
    return true;
}

void gfx_tex_upload_565(GfxTex *t, const uint16_t *src, int w, int h, int stride) {
    if (!t->data || !src) return;
    if (w > t->tw) w = t->tw;
    if (h > t->th) h = t->th;
    uint16_t *d = (uint16_t *)t->data;
    for (int y = 0; y < h; y++) {
        const uint16_t *s = src + (size_t)y * stride;
        uint16_t *row = d + (size_t)y * t->tw;
        for (int x = 0; x < w; x++) {
            uint16_t p = s[x];   /* RRRRRGGGGGGBBBBB -> the GE's BBBBBGGGGGGRRRRR */
            row[x] = (uint16_t)((p >> 11) | (p & 0x07E0) | (p << 11));
        }
    }
    sceKernelDcacheWritebackRange(t->data, (size_t)t->tw * t->th * 2);
    if (g_bound == t->data) g_bound = NULL;   /* rebind next draw, which flushes the texture cache */
}

void gfx_tex_draw(const GfxTex *t, float x, float y, float w, float h,
                  float u0, float v0, float u1, float v1, uint32_t tint) {
    if (!t || !t->data || !g_in_frame) return;
    use_texture_f(t->data, t->fmt == GFX_TEX_8888 ? GU_PSM_8888 : GU_PSM_5650, t->tw, t->th, 6,
                  t->nearest ? GU_NEAREST : GU_LINEAR);
    float iu = 1.0f / t->tw, iv = 1.0f / t->th;
    float a0 = u0 * iu, b0 = v0 * iv, a1 = u1 * iu, b1 = v1 * iv;
    float x0, y0, x1, y1, x2, y2, x3, y3;
    xf(x, y, &x0, &y0);
    xf(x + w, y, &x1, &y1);
    xf(x + w, y + h, &x2, &y2);
    xf(x, y + h, &x3, &y3);
    tv(x0, y0, a0, b0, tint); tv(x1, y1, a1, b0, tint); tv(x2, y2, a1, b1, tint);
    tv(x0, y0, a0, b0, tint); tv(x2, y2, a1, b1, tint); tv(x3, y3, a0, b1, tint);
}

/* ---- text ---------------------------------------------------------------- */

extern unsigned char _binary_font_ttf_start[];
extern unsigned char _binary_font_ttf_end[];

#define ATLAS     512
#define PAGES     3
#define GLYPH_TAB 2048

typedef struct {
    uint32_t key;      /* codepoint | px << 21, 0 for empty */
    uint8_t  page;
    uint16_t x, y;
    uint8_t  w, h;
    int8_t   left, top_off;   /* bitmap_left, ascent - bitmap_top */
    uint16_t advance_x16;     /* advance in 1/16 px */
} Glyph;

static FT_Library g_ft;
static FT_Face g_face;
static bool g_font_ok = false;
static int g_face_px = 0;
static uint8_t *g_page[PAGES];
static int g_pages_used = 0;
static int g_shelf_x = 0, g_shelf_y = 0, g_shelf_h = 0;
static Glyph g_glyphs[GLYPH_TAB];
static bool g_font_reset_pending = false;
static bool g_page_dirty[PAGES];

static void font_reset(void) {
    memset(g_glyphs, 0, sizeof(g_glyphs));
    g_pages_used = g_page[0] ? 1 : 0;
    g_shelf_x = g_shelf_y = g_shelf_h = 0;
    for (int i = 0; i < PAGES; i++) {
        if (g_page[i]) memset(g_page[i], 0, ATLAS * ATLAS);
        g_page_dirty[i] = true;
    }
}

static bool font_init(void) {
    if (FT_Init_FreeType(&g_ft) != 0) return false;
    size_t size = (size_t)(_binary_font_ttf_end - _binary_font_ttf_start);
    if (FT_New_Memory_Face(g_ft, _binary_font_ttf_start, (FT_Long)size, 0, &g_face) != 0) return false;
    g_page[0] = (uint8_t *)memalign(16, ATLAS * ATLAS);
    if (!g_page[0]) return false;
    font_reset();
    g_font_ok = true;
    return true;
}

static void font_frame_begin(void) {
    if (g_font_reset_pending) {
        font_reset();
        g_font_reset_pending = false;
    }
    for (int i = 0; i < PAGES; i++) {
        if (g_page_dirty[i] && g_page[i]) {
            sceKernelDcacheWritebackRange(g_page[i], ATLAS * ATLAS);
            g_page_dirty[i] = false;
        }
    }
}

static void set_px(int px) {
    if (px != g_face_px) {
        FT_Set_Pixel_Sizes(g_face, 0, (FT_UInt)px);
        g_face_px = px;
    }
}

static float ascent_for(float px) {
    return (float)g_face->ascender * px / (float)g_face->units_per_EM;
}

float gfx_line_height(float px) {
    if (!g_font_ok) return px * 1.2f;
    return (float)g_face->height * px / (float)g_face->units_per_EM;
}

static const Glyph *glyph_get(uint32_t cp, int px) {
    if (!g_font_ok || px < 4 || px > 255) return NULL;
    uint32_t key = (cp & 0x1FFFFF) | ((uint32_t)px << 21);
    uint32_t h = (key * 2654435761u) & (GLYPH_TAB - 1);
    for (int probe = 0; probe < GLYPH_TAB; probe++) {
        Glyph *g = &g_glyphs[(h + probe) & (GLYPH_TAB - 1)];
        if (g->key == key) return g;
        if (g->key == 0) {
            if (probe > GLYPH_TAB / 2) { g_font_reset_pending = true; return NULL; }
            set_px(px);
            if (FT_Load_Char(g_face, cp, FT_LOAD_RENDER) != 0) return NULL;
            FT_GlyphSlot s = g_face->glyph;
            int w = (int)s->bitmap.width, hh = (int)s->bitmap.rows;
            if (w > 250 || hh > 250) return NULL;
            /* place on the shelf */
            if (g_shelf_x + w + 1 > ATLAS) {
                g_shelf_x = 0;
                g_shelf_y += g_shelf_h + 1;
                g_shelf_h = 0;
            }
            if (g_shelf_y + hh + 1 > ATLAS) {
                if (g_pages_used >= PAGES) { g_font_reset_pending = true; return NULL; }
                if (!g_page[g_pages_used]) {
                    g_page[g_pages_used] = (uint8_t *)memalign(16, ATLAS * ATLAS);
                    if (!g_page[g_pages_used]) { g_font_reset_pending = true; return NULL; }
                    memset(g_page[g_pages_used], 0, ATLAS * ATLAS);
                }
                g_pages_used++;
                g_shelf_x = g_shelf_y = g_shelf_h = 0;
            }
            int page = g_pages_used - 1;
            if (page < 0) { g_pages_used = 1; page = 0; }
            uint8_t *dst = g_page[page];
            for (int y = 0; y < hh; y++) {
                const uint8_t *src = s->bitmap.buffer + y * s->bitmap.pitch;
                memcpy(dst + (size_t)(g_shelf_y + y) * ATLAS + g_shelf_x, src, (size_t)w);
            }
            /* A glyph added mid-frame is drawn this frame, so write it back now. */
            sceKernelDcacheWritebackRange(dst + (size_t)g_shelf_y * ATLAS, (size_t)(hh + 1) * ATLAS);
            if (g_bound == dst) { flush(); g_bound = NULL; }   /* rebind: flushes the GE texture cache */
            g->key = key;
            g->page = (uint8_t)page;
            g->x = (uint16_t)g_shelf_x;
            g->y = (uint16_t)g_shelf_y;
            g->w = (uint8_t)w;
            g->h = (uint8_t)hh;
            g->left = (int8_t)s->bitmap_left;
            int asc = (int)(ascent_for((float)px) + 0.5f);
            int top_off = asc - s->bitmap_top;
            if (top_off < -128) top_off = -128;
            if (top_off > 127) top_off = 127;
            g->top_off = (int8_t)top_off;
            g->advance_x16 = (uint16_t)((s->advance.x + 2) >> 2);   /* 26.6 to 1/16 */
            g_shelf_x += w + 1;
            if (hh > g_shelf_h) g_shelf_h = hh;
            return g;
        }
    }
    g_font_reset_pending = true;
    return NULL;
}

static uint32_t utf8_next(const char **p) {
    const unsigned char *s = (const unsigned char *)*p;
    uint32_t c = s[0];
    int n = 0;
    if (c < 0x80) n = 0;
    else if ((c & 0xE0) == 0xC0) { c &= 0x1F; n = 1; }
    else if ((c & 0xF0) == 0xE0) { c &= 0x0F; n = 2; }
    else if ((c & 0xF8) == 0xF0) { c &= 0x07; n = 3; }
    else { *p += 1; return '?'; }
    for (int i = 1; i <= n; i++) {
        if ((s[i] & 0xC0) != 0x80) { *p += i; return '?'; }
        c = (c << 6) | (s[i] & 0x3F);
    }
    *p += n + 1;
    return c;
}

float gfx_text_width(float px_f, const char *text) {
    if (!text) return 0;
    int px = (int)(px_f + 0.5f);
    float w = 0;
    const char *p = text;
    while (*p) {
        uint32_t cp = utf8_next(&p);
        if (cp == '\n') break;
        const Glyph *g = glyph_get(cp, px);
        if (g) w += g->advance_x16 / 16.0f;
        else w += px * 0.5f;
    }
    return w;
}

float gfx_text(float x, float y, float px_f, uint32_t color, unsigned flags, const char *text) {
    if (!text || !*text || !g_in_frame) return 0;
    /* The glyphs are rasterised at the size they end up on screen. */
    float s = mat_scale();
    float spx = px_f * s;
    int px = (int)(spx + 0.5f);
    if (px < 4) px = 4;
    float inv = s > 0 ? 1.0f / s : 1.0f;
    float width = gfx_text_width((float)px, text) * inv;
    unsigned align = flags & GFX_ALIGN_MASK;
    if (align == GFX_ALIGN_CENTER) x -= width * 0.5f;
    else if (align == GFX_ALIGN_RIGHT) x -= width;
    float top = y;
    if (flags & GFX_AT_BASELINE) top = y - ascent_for((float)px) * inv;

    float pen = 0;
    const char *p = text;
    while (*p) {
        uint32_t cp = utf8_next(&p);
        if (cp == '\n') break;
        const Glyph *g = glyph_get(cp, px);
        if (!g) { pen += px * 0.5f; continue; }
        if (g->w > 0 && g->h > 0) {
            float gx = x + (pen + g->left) * inv;
            float gy = top + g->top_off * inv;
            float gw = g->w * inv, gh = g->h * inv;
            use_texture(g_page[g->page], GU_PSM_T8, ATLAS, ATLAS, 6);
            float iu = 1.0f / ATLAS;
            float a0 = g->x * iu, b0 = g->y * iu, a1 = (g->x + g->w) * iu, b1 = (g->y + g->h) * iu;
            float x0, y0, x1, y1, x2, y2, x3, y3;
            xf(gx, gy, &x0, &y0);
            xf(gx + gw, gy, &x1, &y1);
            xf(gx + gw, gy + gh, &x2, &y2);
            xf(gx, gy + gh, &x3, &y3);
            if (g_m_identity) {   /* snap to pixels: crisper text */
                float sx = floorf(x0 + 0.5f) - x0, sy = floorf(y0 + 0.5f) - y0;
                x0 += sx; x1 += sx; x2 += sx; x3 += sx;
                y0 += sy; y1 += sy; y2 += sy; y3 += sy;
            }
            tv(x0, y0, a0, b0, color); tv(x1, y1, a1, b0, color); tv(x2, y2, a1, b1, color);
            tv(x0, y0, a0, b0, color); tv(x2, y2, a1, b1, color); tv(x3, y3, a0, b1, color);
        }
        pen += g->advance_x16 / 16.0f;
    }
    return width;
}

float gfx_text_outlined(float x, float y, float px, uint32_t color, uint32_t outline, unsigned flags, const char *text) {
    static const float off[8][2] = { {-1, 0}, {1, 0}, {0, -1}, {0, 1}, {-1, -1}, {1, -1}, {-1, 1}, {1, 1} };
    for (int i = 0; i < 8; i++) gfx_text(x + off[i][0], y + off[i][1], px, outline, flags, text);
    return gfx_text(x, y, px, color, flags, text);
}

/* ---- screenshot ---------------------------------------------------------- */

bool gfx_screenshot(const char *path) {
    FILE *f = fopen(path, "wb");
    if (!f) return false;
    fprintf(f, "P6\n%d %d\n255\n", GFX_W, GFX_H);
    const volatile uint32_t *fb = (const volatile uint32_t *)(0x44000000u + (uintptr_t)g_shown_buf);
    static uint8_t row[GFX_W * 3];
    for (int y = 0; y < GFX_H; y++) {
        for (int x = 0; x < GFX_W; x++) {
            uint32_t p = fb[y * BUF_W + x];
            row[x * 3] = (uint8_t)p;
            row[x * 3 + 1] = (uint8_t)(p >> 8);
            row[x * 3 + 2] = (uint8_t)(p >> 16);
        }
        fwrite(row, 1, sizeof(row), f);
    }
    fclose(f);
    return true;
}
