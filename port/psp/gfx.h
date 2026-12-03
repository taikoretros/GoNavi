/*
 * gfx.h  --  2D renderer for the PSP port, on the GE through sceGu.
 *
 * Coordinates are screen pixels (480x272), y down, through a 2D transform stack so
 * a layout made for a 3DS screen (400x240 or 320x240) can be placed and scaled
 * anywhere on the PSP screen. Colours are 0xAABBGGRR, the same as citro2d.
 * Text is Roboto Condensed (embedded), rasterised with FreeType into a glyph cache.
 */
#ifndef PSP_GFX_H
#define PSP_GFX_H

#include <stdbool.h>
#include <stdint.h>

#define GFX_W 480
#define GFX_H 272

#define GFX_RGBA(r, g, b, a) ((uint32_t)(r) | ((uint32_t)(g) << 8) | ((uint32_t)(b) << 16) | ((uint32_t)(a) << 24))

/* text flags, matching citro2d's values so ui_text() flags pass straight through */
#define GFX_ALIGN_LEFT   (0u << 2)
#define GFX_ALIGN_RIGHT  (1u << 2)
#define GFX_ALIGN_CENTER (2u << 2)
#define GFX_ALIGN_MASK   (3u << 2)
#define GFX_AT_BASELINE  (1u << 0)

bool gfx_init(void);
void gfx_shutdown(void);

void gfx_frame_begin(uint32_t clear_color);
void gfx_frame_end(bool vsync);
/* As gfx_frame_end, calling between() after the GE has finished and before the
 * swap: the slot the PSP's system dialogs (keyboard, Wi-Fi) need to draw in. */
void gfx_frame_end_hook(bool vsync, void (*between)(void));

/* Scissor rectangle in screen pixels; the transform does not apply to it. */
void gfx_clip(int x, int y, int w, int h);
void gfx_clip_reset(void);

/* Transform stack. New drawing goes through the current matrix. */
void gfx_push(void);
void gfx_pop(void);
void gfx_identity(void);
void gfx_translate(float x, float y);
void gfx_rotate(float radians);
void gfx_scale(float sx, float sy);
void gfx_transform_point(float x, float y, float *ox, float *oy);

void gfx_rect(float x, float y, float w, float h, uint32_t c);
void gfx_rect4(float x, float y, float w, float h, uint32_t c_tl, uint32_t c_tr, uint32_t c_bl, uint32_t c_br);
void gfx_rect_outline(float x, float y, float w, float h, float t, uint32_t c);
void gfx_tri(float x0, float y0, uint32_t c0, float x1, float y1, uint32_t c1, float x2, float y2, uint32_t c2);
void gfx_circle(float cx, float cy, float r, uint32_t c);
void gfx_ring(float cx, float cy, float r, float t, uint32_t c);
void gfx_line(float x0, float y0, float x1, float y1, float thickness, uint32_t c0, uint32_t c1);
/* Thick polyline with round joins; clipped to the screen first so far-off points are safe. */
void gfx_polyline(const float *xy, int count, float thickness, uint32_t c);

/* ---- textures ------------------------------------------------------------ */
typedef enum { GFX_TEX_5650 = 0, GFX_TEX_8888 = 3 } GfxTexFormat;

typedef struct {
    void    *data;      /* 16-byte aligned, power-of-two stride */
    uint16_t w, h;      /* image size */
    uint16_t tw, th;    /* texture size, powers of two, at most 512 */
    uint8_t  fmt;       /* GfxTexFormat */
    uint8_t  nearest;   /* sample without smoothing (dot-matrix art at whole scales) */
} GfxTex;

/* Converts RGBA8888 rows into a new texture. False if out of memory or too big. */
bool gfx_tex_from_rgba(GfxTex *t, const uint8_t *rgba, int w, int h, GfxTexFormat fmt);
void gfx_tex_free(GfxTex *t);
/* An empty (black) RGB565 texture, for pictures that change every frame. */
bool gfx_tex_alloc_565(GfxTex *t, int w, int h);
/* Copies w x h pixels of standard RGB565 (red in the top bits) into the
 * texture. Call outside a frame: the GE reads the texture while
 * the frame list runs. */
void gfx_tex_upload_565(GfxTex *t, const uint16_t *src, int w, int h, int stride);
/* Draws the texture's (u0,v0)-(u1,v1) image pixels into the rectangle. */
void gfx_tex_draw(const GfxTex *t, float x, float y, float w, float h,
                  float u0, float v0, float u1, float v1, uint32_t tint);

/* ---- text ---------------------------------------------------------------- */
/* px is the font's pixel size (em). y is the top of the line unless GFX_AT_BASELINE.
 * Returns the advance width of the text in pixels. */
float gfx_text(float x, float y, float px, uint32_t color, unsigned flags, const char *utf8);
float gfx_text_width(float px, const char *utf8);
float gfx_line_height(float px);
/* Draws text with a 1 px dark outline, for labels over the map. */
float gfx_text_outlined(float x, float y, float px, uint32_t color, uint32_t outline, unsigned flags, const char *utf8);

/* Saves the frame that was just finished, as a binary PPM (480x272). */
bool gfx_screenshot(const char *path);

/* Frames drawn so far. */
uint32_t gfx_frame_count(void);

#endif /* PSP_GFX_H */
