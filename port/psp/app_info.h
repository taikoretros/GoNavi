/*
 * app_info.h  --  name, version and data folder of the PSP app.
 *
 * Change the name here (and PSP_EBOOT_TITLE / TARGET in the Makefile).
 */
#ifndef APP_INFO_H
#define APP_INFO_H

#define APP_NAME     "GoNavi"
#define APP_TAGLINE  "Navigation for the PSP Go"
#define APP_VERSION  "1.0.1"

/* Data folder at the root of the storage the EBOOT runs from (ef0: on a PSP Go,
 * ms0: on a Memory Stick). The shared code addresses it as sdmc:/3ds_google_maps;
 * ctru_shim.c maps that name here. */
#define APP_DATA_DIR "GoNavi"
/* Folder name of earlier builds, moved to APP_DATA_DIR on first start. */
#define APP_OLD_DATA_DIR "3ds_google_maps"

#endif
