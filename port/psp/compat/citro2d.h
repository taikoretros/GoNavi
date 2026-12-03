/*
 * citro2d.h  --  The subset of citro2d the shared drawing modules use
 * (alerts_ui.c, speedo_render.c, speedo_ui.c, navi_retro.c), drawn by the PSP
 * renderer in port/psp/gfx.c. Colours keep citro2d's packing (0xAABBGGRR), which is
 * also the PSP GE's 8888 vertex colour, so they pass straight through.
 */
#ifndef PSP_COMPAT_CITRO2D_H
#define PSP_COMPAT_CITRO2D_H

#include <stdbool.h>
#include <stdint.h>
#include "3ds.h"
#include "gfx.h"

#define C2D_AlignLeft   (0u << 2)
#define C2D_AlignRight  (1u << 2)
#define C2D_AlignCenter (2u << 2)
#define C2D_AlignJustified (3u << 2)
#define C2D_AlignMask   (3u << 2)
#define C2D_WithColor   (1u << 1)
#define C2D_AtBaseline  (1u << 0)

static inline u32 C2D_Color32(u8 r, u8 g, u8 b, u8 a) {
    return (u32)r | ((u32)g << 8) | ((u32)b << 16) | ((u32)a << 24);
}

static inline u32 C2D_Color32f(float r, float g, float b, float a) {
    #define C2D__CL(v) ((v) <= 0.0f ? 0u : (v) >= 1.0f ? 255u : (u32)((v) * 255.0f + 0.5f))
    return C2D__CL(r) | (C2D__CL(g) << 8) | (C2D__CL(b) << 16) | (C2D__CL(a) << 24);
    #undef C2D__CL
}

static inline bool C2D_DrawRectSolid(float x, float y, float z, float w, float h, u32 clr) {
    (void)z; gfx_rect(x, y, w, h, clr); return true;
}

static inline bool C2D_DrawRectangle(float x, float y, float z, float w, float h,
                                     u32 c0, u32 c1, u32 c2, u32 c3) {
    (void)z; gfx_rect4(x, y, w, h, c0, c1, c2, c3); return true;
}

static inline bool C2D_DrawCircleSolid(float x, float y, float z, float radius, u32 clr) {
    (void)z; gfx_circle(x, y, radius, clr); return true;
}

static inline bool C2D_DrawTriangle(float x0, float y0, u32 c0, float x1, float y1, u32 c1,
                                    float x2, float y2, u32 c2, float depth) {
    (void)depth; gfx_tri(x0, y0, c0, x1, y1, c1, x2, y2, c2); return true;
}

static inline bool C2D_DrawLine(float x0, float y0, u32 c0, float x1, float y1, u32 c1,
                                float thickness, float depth) {
    (void)depth; gfx_line(x0, y0, x1, y1, thickness, c0, c1); return true;
}

#endif /* PSP_COMPAT_CITRO2D_H */
