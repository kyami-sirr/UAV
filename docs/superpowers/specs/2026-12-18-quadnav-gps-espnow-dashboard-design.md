# QuadNav: GPS home, ESP-NOW link, web dashboard — design

## Intent
The user wants three things:
- Fly waypoints that sit on real map coordinates.
- Command the drone wirelessly instead of over a USB cable.
- Use a dashboard that feels like INAV Configurator, so the drone is easy to operate and to calibrate.

Constraints that shape all three:
- There is no RC transmitter, so the laptop is the only control and kill path.
- The drone is still on the ball-joint rig. Movement stays simulated in rig mode, and attitude control is real.

Link path: laptop dashboard → USB → ground ESP32 → ESP-NOW → drone ESP32.

## Goals
1. **Rig home from real GPS.** In rig mode, arming takes the home position from the real GPS once the fix is good. Waypoints are then real points on a map around the user.
2. **ESP-NOW link.**
   - A new ground sketch acts as a bridge between USB serial and ESP-NOW.
   - The drone firmware accepts commands from USB and from ESP-NOW, and mirrors its output to both.
   - A link-loss failsafe protects the drone while it is armed.
3. **Web dashboard.**
   - One HTML page opened in Chrome. Web Serial connects to the ground ESP32, or straight to the drone over USB, because the protocol is the same text CLI.
   - Tabs: Setup, Calibration, Mission Control (map), Configuration, CLI.

## Non-goals
- No handheld joystick remote.
- No free-flight tuning.
- No MSP protocol, no INAV branding, no offline map tiles.
- No GPS-driven navigation while on the rig, because the rig cannot move.

## Approaches
**Dashboard technology**
- *Chosen:* a single HTML page with Web Serial and Leaflet. INAV Configurator is itself a web app, Chrome is already installed, nothing needs installing, and the map comes for free.
- *Rejected:* growing the Tk app. It needs a pip map library and looks nothing like INAV.

**ESP-NOW pairing**
- *Chosen:* automatic pairing. The drone broadcasts a beacon until a ground station answers, then both sides switch to unicast. This avoids hard-coding MAC addresses, so the user's existing `codemasterfc` board or any other ESP32 works.
- *Rejected:* hard-coded MACs like the old master. That means a rebuild every time a board changes.

**Wire format**
- *Chosen:* the existing text CLI, tunnelled unchanged. One protocol serves USB and radio, and the dashboard only ever parses CLI text.
- *Rejected:* a binary MSP-like protocol. It doubles the parsing code, and the link speed doesn't need it.

## Design
**1. GPS home (firmware)**
- New setting `rig_home_gps`, default 1.
- When it is 1, `arm` in rig mode requires a real 3D fix with at least 6 satellites and hacc of 5 m or less. The rig home is then set to the real lat/lon.
- If the fix is not good enough, arm is refused with a message showing the satellite count and accuracy, plus a hint: "set rig_home_gps 0 untuk di dalam ruangan".
- When it is 0, arming uses `rig_home_lat_e7`/`lon_e7` as today.

**2. Telemetry**
- Five CSV columns are appended to `tele`: `hacc, lat_e7, lon_e7, home_lat_e7, home_lon_e7`. The dashboard needs them for the map.
- The Tk UI's column list is updated to match.

**3. ESP-NOW frame**
- Layout: `'Q','N', type, seq, payload (≤ 240 B)` on channel 1, in WiFi STA mode.
- Frame types:
  - `LINE`: a command line, ground → drone.
  - `OUT`: an output text chunk, drone → ground.
  - `HB`: a heartbeat, ground → drone at 10 Hz.
  - `BEACON`: drone → broadcast, sent while unpaired.
- **Drone side:**
  - The ESP-NOW receive callback queues data into a ring buffer, and the main loop feeds the CLI from it.
  - Output is buffered and sent in chunks of up to 240 B.
  - The 1 kHz loop must stay at a 1000 µs mean.
- **Ground sketch** (`quadnav-esp32/ground/ground.ino`):
  - Forwards USB lines as `LINE` frames and prints `OUT` frames to USB.
  - Sends `HB` only while the dashboard keeps the USB side alive: any byte from the PC counts as alive, and the dashboard sends a keep-alive line every 200 ms. Closing the dashboard or unplugging the laptop therefore stops the heartbeats.
  - The BOOT button (GPIO0) sends `kill` repeatedly.
  - Prints the pairing state.

**4. Link failsafe (drone)**
- New setting `link_timeout_ms`, default 500.
- If the drone was armed by a command that arrived over ESP-NOW and no frame has been heard for `link_timeout_ms`:
  - in rig mode: kill;
  - otherwise: land.
- A drone armed over USB is not affected, which keeps today's behaviour.
- A PC test covers both branches.

**5. Dashboard** (`quadnav-esp32/dashboard/index.html`, Leaflet and three.js from CDN)
- **Setup:**
  - a 3D quad model driven by roll, pitch and heading;
  - arm state, mode, nav state, altitude;
  - GPS sats, fix and hacc;
  - link state;
  - ARM, Takeoff, Land, RTH and Disarm buttons, plus a big KILL (also on the Space key);
  - a warning before ARM on the rig if the GPS fix is not ready.
- **Calibration:** accelerometer level (`calib level`) and compass (`calib mag` … `calib mag stop`), with step instructions and the drone's replies shown.
- **Mission Control:**
  - an OSM map with the drone, home and the waypoint path;
  - click to add a waypoint, and edit its altitude, action (waypoint, hold N s, land) and speed in a list;
  - "Kirim ke drone" sends `wp clear` plus the `wp add`/`hold`/`land` lines; then Save (`mission save`), Load (`mission load` + `wp list`), Start, Pause and Resume.
- **Configuration:** `dump` is parsed into an editable table; Save sends `set` lines followed by `save`. Armed-locked settings show the drone's error message.
- **CLI:** a free terminal.
- **Connection:** a Connect button that uses Web Serial at 115200 with RTS/DTR low, the same as the Tk fix.

## Testing
- **Firmware (PC tests):**
  - the GPS-home arm gate;
  - telemetry column count;
  - ESP-NOW frame encode/decode and chunking, as pure C++ in `fc_link.{h,cpp}`;
  - the link failsafe.
- **Dashboard:** a `?selftest` URL that runs the telemetry and dump parsers.
- **On hardware:**
  1. The drone over USB with the dashboard.
  2. Ground plus drone over ESP-NOW with the props off: check the failsafe by closing the dashboard while armed and confirming the motors stop.
  3. Then the rig mission with props on.

## Left to the builder
- Visual details of the dashboard.
- The exact layout of the ring buffer.
