/* ctru_shim.h  --  PSP-only helpers from ctru_shim.c. */
#ifndef PSP_CTRU_SHIM_H
#define PSP_CTRU_SHIM_H

#include <stddef.h>

/* romfs:/ maps to <folder of the EBOOT>/romfs/. Pass argv[0]. */
void ctru_shim_set_app_dir(const char *eboot_path);
/* Translates sdmc:/ and romfs:/ paths; returns in unchanged otherwise. */
const char *ctru_path(const char *in, char *buf, size_t size);
/* Moves <dev>/3ds_google_maps (earlier builds) to <dev>/GoNavi if that doesn't exist
 * yet. Call after ctru_shim_set_app_dir, before anything opens a file. */
const char *ctru_shim_migrate_data(void);
/* Sets TZ from the PSP's system settings so localtime() gives local time. */
void ctru_shim_init_timezone(void);

#endif
