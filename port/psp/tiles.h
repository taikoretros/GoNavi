/*
 * tiles.h  --  Slippy-map tiles for the PSP port.
 *
 * Tiles come from network.c's download_tile_with_curl (offline tile pack, then the
 * Memory Stick cache, then OpenStreetMap over HTTPS), are decoded by two worker
 * threads and drawn by gfx. While a tile loads, the nearest cached ancestor is
 * drawn scaled up in its place.
 */
#ifndef PSP_TILES_H
#define PSP_TILES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TILE_PX 256

size_t tiles_measure_heap(void);   /* first thing in main */
bool tiles_init(void);
void tiles_shutdown(void);

/* World pixel coordinates at a zoom level (Web Mercator, 256 px tiles). */
void geo_to_world(double lat, double lon, int zoom, double *wx, double *wy);
void world_to_geo(double wx, double wy, int zoom, double *lat, double *lon);

/* Draws the map so that world point (cwx, cwy) at zoom lands on screen point
 * (view_cx, view_cy), rotated by rot (radians, positive turns the map clockwise)
 * and scaled by scale (1 = native). Clipped to the rectangle x,y,w,h. */
void tiles_draw(double cwx, double cwy, int zoom, float scale, float rot,
                float view_cx, float view_cy, int x, int y, int w, int h, bool night);

/* Drops every decoded tile. */
void tiles_flush(void);

int tiles_loading(void);   /* requests in flight */
/* Forgets failed tiles so they load again at once, e.g. when Wi-Fi comes up. */
void tiles_retry_failed(void);
int tiles_cached(void);    /* decoded tiles held */

#endif /* PSP_TILES_H */
