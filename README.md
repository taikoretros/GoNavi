# GoNavi

Car navigation for the PSP Go: an OpenStreetMap street map, address search, turn-by-turn routes with voice guidance (English or Japanese), a speedometer, retro navi panels and speed camera alerts. The PSP has no GPS, so it uses your phone's position over Wi-Fi.

The PSP version of [3DS Navi](https://github.com/taikoretros/3DS-Navi), built from the same code. Based on [3DS Maps](https://github.com/Oldhimaster1/3ds-Google-Maps) by Oldhimaster1.

Tested in the PPSSPP emulator. Earlier builds ran on a real PSP Go; this one hasn't been tried there yet.

## Install

Needs custom firmware (6.60/6.61 with ARK, PRO or ME).

1. Download `GoNavi-<version>.zip` from Releases.
2. Copy its `PSP` and `GoNavi` folders to the root of the PSP Go's storage (or a Memory Stick).
3. Start GoNavi from the Game menu.

Controls and phone setup are in [README_PSP.txt](port/psp/README_PSP.txt), which comes in the zip as `README.txt`.

## Connect your phone

Put the PSP and the phone on the same Wi-Fi: in a car, the phone's hotspot on 2.4 GHz with WPA2, not WPA3 (on an iPhone, turn on Maximize Compatibility). Then open Menu > Phone GPS link and either scan the QR code with the phone's browser, or run GPS2IP (iPhone) or gpsdRelay (Android). The QR link carries a pairing code, so other devices on the network can't send positions.

If the PSP can't join the Wi-Fi, Phone GPS link says why and tries again; TRIANGLE there opens the PSP's own network screen.

## Build

Needs [pspdev](https://github.com/pspdev/pspdev) with curl, mbedtls, freetype, libpng, bzip2 and zlib.

```
make -C port/psp release    # GoNavi-<version>.zip
```

## Credits

MIT licence, see [LICENSE](LICENSE). Libraries, font and voices: [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md).

Map data © OpenStreetMap contributors (ODbL). Routes by OSRM, search by Nominatim.

Maps, search and speed camera downloads use HTTPS with certificate checks. Routes use plain HTTP, because the OSRM server only accepts TLS 1.3, which the PSP's TLS library can't do, so a route's start and end are visible on the network.

GPS speed is an estimate and road alerts can be wrong or missing. Follow the road signs and don't use the app while driving. Not connected to Sony, Nintendo or any car navigation maker.
