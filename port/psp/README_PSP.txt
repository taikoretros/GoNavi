GoNavi 1.0.1 - GPS navigation for the PSP Go
============================================

An OpenStreetMap street map, address search, turn-by-turn routes with spoken
guidance (English or Japanese), speed camera and bump alerts, a speedometer and
retro navi panels. The PSP has no GPS, so the position comes from your phone
over Wi-Fi.

Works on any PSP with custom firmware (ARK-4/ARK-5, PRO, ME on 6.60 or 6.61).
Built for the PSP Go. It also starts on the smaller memory of a PSP-1000 (with a
smaller map cache), checked in the emulator only.

Status: tested in the PPSSPP emulator. Report problems with the debug log
(see "When something goes wrong" below).

Install
-------
Copy the PSP and GoNavi folders in this package to the root of the storage:
the PSP Go's internal storage, or a Memory Stick.

  PSP/GAME/GoNavi/EBOOT.PBP   the app
  GoNavi/voice/en.vpk         English voice
  GoNavi/voice/ja.vpk         Japanese voice
  GoNavi/alerts.bin           speed cameras and bumps (Abu Dhabi)

The data folder is on the same storage as the app. Upgrading from an earlier
build (PSP/GAME/3dsmaps and a 3ds_google_maps folder)? Delete PSP/GAME/3dsmaps;
GoNavi moves 3ds_google_maps to GoNavi by itself on its first start. A copy of
the folder from the 3DS app works the same way (favourites, offline tile packs,
tile cache, settings, gps.cfg).

Wi-Fi
-----
The app connects to saved network connection 1 when it starts. Make one in
the PSP's Settings > Network Settings first, ideally your phone's hotspot so the
phone and the PSP are on the same network. The PSP only joins 2.4 GHz networks
with WPA2 (or WPA), not WPA3: on an iPhone turn on Maximize Compatibility, on
Android pick 2.4 GHz and WPA2. On a PSP Go, flight mode must be off; on other
models, the Wi-Fi switch must be on. Settings in the app can pick another
connection number, or open the system network dialog.

If it doesn't connect, Phone GPS link says how far it got (hotspot not found,
hotspot refused the PSP, or no IP address) and tries again every 10 seconds,
up to five times. CROSS tries at once; TRIANGLE opens the PSP's own network
screen, which shows the system's error message.

Position from the phone
-----------------------
Menu (TRIANGLE) > Phone GPS link shows both ways:

  Phone browser:  scan the QR code (or type the https address shown),
                  accept the certificate warning once, allow location, and
                  keep the page open. The address ends in a pairing code
                  (?k=...): positions without it are ignored, so other
                  devices on the same Wi-Fi can't move your car on the map.
                  Each PSP makes its own certificate on first use.
  Phone app:      GPS2IP (iPhone) or gpsdRelay (Android) with its NMEA server
                  on. The PSP connects to the phone at the network gateway,
                  port 11123. If the phone isn't the gateway, set its address in
                  Settings > Phone app address.

Settings > GPS source > Simulated drive drives along the current route without
a phone, for trying the app.

Using it with the PSP Go closed
-------------------------------
With the PSP Go slid shut, the screen stays on and L/R still work: they zoom the
map. Set the route up first. While
a route is active the app keeps the screen on and the PSP awake. HOLD (power
switch down) locks the buttons and keeps the app running. Real sleep mode
(power switch up) stops the app.

Controls
--------
Map
  Analog stick / D-pad   move the map
  L / R                  zoom out / in
  SQUARE                 follow the GPS position
  CROSS                  the point under the cross: navigate here, what's
                         here, save as favourite
  START                  navigate: search, favourites, recent places
  TRIANGLE               menu
  SELECT                 navi view > speedometer > map
  CIRCLE                 while navigating: repeat the instruction
Lists
  UP / DOWN choose, LEFT / RIGHT change a setting, CROSS select, CIRCLE back.

Speedometer
-----------
The map shows your speed in the bottom left, red when you are over the limit,
with the road's limit beside it (Settings > Speedometer on map turns it off).
Menu > Speedometer is the full-screen gauge with trip figures.

When something goes wrong
-------------------------
GoNavi writes GoNavi/debug.log on every start. If it crashes or freezes, connect
the PSP to a computer (Settings > USB Connection) and send that file with the
report: its last lines show what the app was doing.

Data and credits
----------------
Map data (c) OpenStreetMap contributors (ODbL).
Routes from the OSRM demo server, search from Nominatim: both are free
services with fair-use limits. Maps, search and speed camera downloads use
HTTPS with certificate checks. Routes use plain HTTP, because the OSRM server
only accepts TLS 1.3, which the PSP can't do; the route's start and end are
visible to the network on the way. Font: Roboto Condensed (Apache License 2.0).
Based on 3DS Maps by Oldhimaster1 (MIT). Licences: LICENSE.txt and
THIRD_PARTY_LICENSES.txt in this package.
