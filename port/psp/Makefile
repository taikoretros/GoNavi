# GoNavi: GPS navigation for the PSP Go, built from the 3DS Navi
# sources. Needs the PSP toolchain (pspdev) with psp-config on PATH.
#
#   make                 -> EBOOT.PBP (release)
#   make EMU_TEST=1      -> EBOOT.PBP that runs <dev>/GoNavi/psp_test.txt
#                           (scripted input and screenshots, for PPSSPP)
#   make package         -> dist/ with the storage layout (PSP/GAME/GoNavi, GoNavi/)
#   make release         -> GoNavi-<version>.zip of dist/, for a GitHub release

TARGET = gonavi
APP    = GoNavi
VERSION := $(shell grep 'define APP_VERSION' app_info.h | cut -d'"' -f2)
ROOT   = ../..

# Shared modules compiled unchanged from source/. The 3DS-only ones get libctru and
# citro2d from compat/ (ctru_shim.c, gfx.c).
CORE_SRC = gps_parse gps_source gps_sim speedo route nav_guidance logging app_settings \
           alerts qrcode network tilepack nav gps gps_nmea gps_server alerts_ui \
           voice voice_text beep speedo_render speedo_ui navi_retro
PSP_SRC  = main gfx ctru_shim psp_net tiles platform_psp stb_image entropy

OBJS = $(addsuffix .o,$(PSP_SRC)) $(addsuffix .o,$(CORE_SRC)) font.o font_bold.o about.o

VPATH = . $(ROOT)/source $(ROOT)/platform/psp

INCDIR   = compat . $(ROOT)/include $(PSPDEV)/psp/include/freetype2
CFLAGS   = -G0 -Wall -O2 -D__PSP__ -DPSP_PORT -std=gnu11 -Wno-unused-function
# How the app names itself to the tile, search and routing servers (their usage
# policies ask for an accurate User-Agent).
CFLAGS  += -DAPP_USER_AGENT='"$(APP)/$(VERSION) (PSP)"' -DAPP_USER_AGENT_ALERTS='"$(APP)/$(VERSION) (PSP; road alerts)"'
ifeq ($(EMU_TEST),1)
CFLAGS  += -DEMU_TEST=1
endif
CXXFLAGS = $(CFLAGS) -fno-exceptions -fno-rtti
ASFLAGS  = $(CFLAGS)

WRAPS   = fopen stat mkdir opendir remove rename unlink rmdir select accept
LDFLAGS = $(addprefix -Wl$(comma)--wrap=,$(WRAPS))
comma  := ,

# Order matters: every PSP system-library stub must be pulled in one pass, or
# psp-fixup-imports reports "stubs out of order" and calls land on the wrong NIDs.
# So the C runtime pieces that call into the network stack (cglue, pthread) come
# first, then each stub library once.
LIBS = -lcurl -lmbedtls -lmbedx509 -lmbedcrypto -lfreetype -lpng -lbz2 -lz -lm \
       -lpthreadglue -lpthread -lcglue \
       -lpspgum -lpspgu -lpspvfpu -lpspaudio -lpspdebug -lpspdisplay -lpspge -lpspctrl -lpsppower \
       -lpsputility -lpsprtc -lpspnet_inet -lpspnet_resolver -lpspnet_apctl -lpspnet -lpspwlan

EXTRA_TARGETS   = EBOOT.PBP
PSP_EBOOT_TITLE = GoNavi
PSP_EBOOT_ICON  = assets/ICON0.PNG
PSP_FW_VERSION  = 660
BUILD_PRX = 1
# MEMSIZE=1: the 52 MB user memory of the PSP-2000 and later, PSP Go included. The SDK
# default (2) is not honoured by every custom firmware; 1 is.
PSP_LARGE_MEMORY = 1

PSPSDK = $(shell psp-config --pspsdk-path)
include $(PSPSDK)/lib/build.mak

# Their device halves (Overpass fetch, voice playback) sit under __3DS__; every call
# they make is provided by compat/ and ctru_shim.c.
alerts_ui.o voice.o: CFLAGS += -D__3DS__

# EMU_TEST changes main.c, ctru_shim.c and psp_net.c: rebuild them when the mode changes, so
# a release never keeps test objects (and the reverse).
BUILD_MODE := $(if $(filter 1,$(EMU_TEST)),test,release)
.build_mode: FORCE
	@echo $(BUILD_MODE) | cmp -s - $@ || echo $(BUILD_MODE) > $@
main.o ctru_shim.o psp_net.o: .build_mode
# build.mak doesn't track headers; these hold the name and the paths.
main.o ctru_shim.o: app_info.h
main.o: gfx.h
gfx.o tiles.o: gfx.h tiles.h
.PHONY: FORCE package release
FORCE:

about.o: assets/about_psp.txt
	cp assets/about_psp.txt assets/about.txt
	cd assets && psp-objcopy -I binary -O elf32-littlemips -B mips:allegrex about.txt ../about.o

font.o: assets/font.ttf
	cd assets && psp-objcopy -I binary -O elf32-littlemips -B mips:allegrex font.ttf ../font.o

font_bold.o: assets/font_bold.ttf
	cd assets && psp-objcopy -I binary -O elf32-littlemips -B mips:allegrex font_bold.ttf ../font_bold.o

# The licences go with the binary (Apache-2.0 and LGPL ask for their texts). The
# GoNavi licence file sits here in the development tree, at the top in the public one.
package: EBOOT.PBP
	rm -rf dist
	mkdir -p dist/PSP/GAME/$(APP) dist/$(APP)/voice
	cp EBOOT.PBP dist/PSP/GAME/$(APP)/
	cp $(ROOT)/data/voice/en.vpk $(ROOT)/data/voice/ja.vpk dist/$(APP)/voice/
	cp $(ROOT)/data/alerts_pack.bin dist/$(APP)/alerts.bin
	cp README_PSP.txt dist/README.txt
	cp $(ROOT)/LICENSE dist/LICENSE.txt
	cp $(firstword $(wildcard THIRD_PARTY_LICENSES.md) $(ROOT)/THIRD_PARTY_LICENSES.md) dist/THIRD_PARTY_LICENSES.txt

release: package
	rm -f $(APP)-$(VERSION).zip
	cd dist && python3 -c "import shutil; shutil.make_archive('../$(APP)-$(VERSION)', 'zip', '.')"
	@echo $(APP)-$(VERSION).zip
