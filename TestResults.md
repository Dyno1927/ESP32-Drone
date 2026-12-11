# Test Results — Phase A bench firmware

Date: 2026-12-11. Firmware flashed from commit `b043b31` ("I built my ESP32
drone bench-test firmware").

## Environment

- PlatformIO Core 6.2.0 (installed user-locally via `uv tool install platformio`)
- Platform `espressif32@6.9.0` → Arduino-ESP32 core **2.0.17** (the 6.9.0
  platform ships core 2.x, hence the `ledcSetup`/`ledcAttachPin` API in
  `src/main.cpp`)
- Board `esp32dev`, port `/dev/ttyUSB0` (CP210x). The port was mode 660
  `root:uucp` and my user isn't in `uucp`, so esptool reported a misleading
  "port doesn't exist" until a temporary `sudo chmod 666 /dev/ttyUSB0`
  (replug resets it; permanent fix is joining the `uucp` group).

## Build + flash

- `pio run` — **SUCCESS**. RAM 6.7% (22004/327680 B), Flash 23.1%
  (302469/1310720 B).
- `pio run -t upload --upload-port /dev/ttyUSB0` — **SUCCESS**, hash
  verified (302832 bytes written), board hard-reset into the new firmware.
- Note: `src/test.c` was an unrelated 16-byte scratch file
  (`#include <Ardi`) that appeared in `src/` mid-session. I left it untouched
  and excluded it via `build_src_filter` so the build could proceed; its
  owner removed it afterwards and the filter was then dropped.

## Serial checks (props off, motor battery disconnected, IMU not wired yet)

| Check | Result |
|-------|--------|
| `ping` | `pong uptime_ms=…` — exactly one reply per ping on retest |
| `status` | `armed=no`, all motors target/output 0% on GPIO12/13/14/15 ✓ |
| `imu` | "imu not ready" — **expected**: MPU6050 is not wired yet |
| `throttle 20` (disarmed) | refused: "not armed" ✓ |
| `m1 20` (disarmed) | refused: "not armed" ✓ |
| `disarm` | `DISARMED (serial command) - all motors off` ✓ |

### Anomaly logged, not reproduced

The very first serial open after upload produced a large burst of repeated
`pong uptime_ms=21413` lines (uptime frozen). A counted retest immediately
after was clean: initial drain 0 lines, one `ping` → one `pong`
(uptime advancing normally, 75719 → 77738 ms). Treating it as a transient
around the first post-upload port open; if it recurs in the monitor, capture
it before resetting. Later commands in that first session (status/imu/
refusals/disarm) all behaved correctly.

## Not yet verified (next bench steps)

1. **MPU6050** — not wired yet. Wire per `PinMapping.md` (VCC→3V3, GND,
   SCL→GPIO22, SDA→GPIO21, AD0→GND), then expect `imu MPU6050 ready` and a
   sane `imu` sample (~1 g on Z when level; pitch/roll change on tilt).
2. **Motors** — needs the motor battery + flyback diodes/pull-downs fitted,
   props **off**, then `arm` + `test 1`…`test 4` and direction checks.
3. **LiteWing Wi-Fi control** — phase B, deliberately not in this firmware;
   the app protocol gets checked against real traffic first.

## Flight firmware flash (2026-12-11, later same day)

`src/main.cpp` replaced with the full flight firmware (IMU + complementary
attitude + PID/X-mixer + SoftAP/UDP CRTP+text + failsafes + battery ADC).

- Build: SUCCESS — RAM 14.0%, Flash 61.7% (Wi-Fi stack included).
- Flash: first attempt died at the esptool stub stage ("No serial data
  received"); retry **SUCCESS**, hash verified, hard reset.
- Serial (USB-powered, battery disconnected): `ping`→`pong` once,
  `status`→ disarmed/flight-mode, motors 0% on GPIO12–15,
  `throttle 20` disarmed→refused, `disarm`→motors off. All single-response.
- `imu=NOT FOUND` at 0x68 and 0x69 — MPU6050 still not wired/powered.
  Flight-arm correctly refuses until it's present + calibrated.
- `volt` reads 0.44 V raw (no divider fitted to GPIO35); low-battery cutoff
  stays OFF until `kBatteryDividerFitted=true` after fitting + calibration.

## App-link fix (2026-12-11, later)

Phone joined `ESP32-Drone` AP fine, but LiteWing app Link said "no drone
found". Causes found against Espressif's ESP-Drone communication docs and
Crazyflie CRTP link spec, all fixed in firmware:

1. Drone-side UDP port is **2390** (2399 is the app's port). Firmware now
   listens on 2390 primary + 2399 secondary.
2. Link probe = CRTP port 15 ch0 **echo** packet: firmware now echoes it
   back unaltered, and answers ch1 source probes with an id packet.
3. ESP-Drone packets carry a trailing 1-byte checksum (sum mod 256) and
   commander layout roll/−pitch/yaw/thrust — parser updated (standard
   Crazyflie layout kept as no-checksum fallback).

Rebuilt + reflashed SUCCESS (hash verified); serial sanity clean
(ping/status/imu-refusal/disarm all single-response). Live app-link
retest is with the phone on the AP — a laptop-side python echo probe
(`/tmp/opencode/udp_link_test.py`) is ready if needed; not run because
the laptop's Wi-Fi is on the home network, not the drone AP).

Second link attempt: AP renamed to the official `LiteWing_<MAC>` pattern
(password unchanged) and firmware gained UDP packet logging
(`UDP rx ...` serial lines + `udp_packets_received` in `status`).
Rebuilt/reflashed SUCCESS; serial `status` confirms AP
`LiteWing_B8BB11844DC1` @ 192.168.4.1:2390, `udp_packets_received=0`.
A 45 s pyserial capture produced zero UDP logs — but also a 39 MB log
from a pyserial chunk-duplication artifact on this host/port (impossible
over a 115200 baud wire); a raw-termios probe read the same port clean
(0 bytes idle). The capture window also likely expired before the phone
could join the renamed AP and tap Link. Retest uses raw capture with the
phone pre-joined and ready.

Third link attempt: a synced 120 s raw capture with the phone pre-joined
recorded **zero bytes / zero UDP packets** while Link was tapped — the app
traffic never reached the drone. Root cause found in Espressif's
`wifi_esp32.c` and LiteWing client docs: clients hardcode
`udp://192.168.43.42`, but our AP was the ESP32 default `192.168.4.1`.
Firmware now configures the SoftAP to `192.168.43.42/24` (gateway itself).
Rebuilt/reflashed SUCCESS; raw-port `status` confirms
`wifi AP LiteWing_B8BB11844DC1 udp/2390 ip 192.168.43.42`.

Fourth link attempt (the real protocol bug): with the correct IP, a synced
raw capture showed the phone app streaming commander packets plus repeated
`FD 00 FD` probes from 192.168.43.43:2399. `0xFD` is CRTP port 15 with
reserved bits set — channel is only the low 2 bits (=1, source), but the
firmware masked the low nibble (13) and silently dropped every source
probe, so the app never got its "drone found" reply. Fixed: channel =
header & 0x03 for link + commander ports; source reply payload now
`Bitcraze Crazyflie ESP32-Drone` (33 bytes incl. checksum); arm-refusal
serial prints rate-limited to 1/s and auto-arm attempts throttled to
2/s (the app streams setpoints continuously, previously flooding serial
with `arm refused` lines while the IMU is unwired).
Rebuilt/reflashed SUCCESS. Laptop-over-Wi-Fi probe (joined the drone AP,
DHCP 192.168.43.43/44): ping OK, echo exact-match PASS, plain F1 source
PASS, phone-style FD source PASS, phone-style FC echo PASS, text PING→pong.

Post-fix capture: FD source probes kept repeating even with the exact
Crazyflie string, and the app's first packets in the window were CRTP
logging (port 5, header 0x5D) block-setup packets — the LiteWing app wants
Crazyflie log/TOC emulation before it declares a link. No alternative
Play app speaks this protocol (ESP-Drone's listing is removed; Bitcraze
Crazyflie Client is BLE/USB only). Instead the firmware now serves a
browser controller at http://192.168.43.42/ (WebServer, pad + sliders +
/arm /disarm /set endpoints). Laptop-over-Wi-Fi test: page serves,
`/arm`→ERR (IMU unwired, correct), `/set` disarmed→ERR, `/disarm`→OK.
Rebuilt/reflashed SUCCESS (hash verified).

IMU detection fix: bus scan ACKed 0x68 on SDA21/SCL22 (wiring/power/AD0 all
correct, module LED lit), but WHO_AM_I read 0x70 at both 400 kHz and
100 kHz — the module is an MPU6500 (register-compatible for accel/gyro),
not an MPU6050 despite the silkscreen. Probe now accepts WHO 0x68/0x70.
Also added `scan`/`who` serial diagnostics and IMU re-probe on `imu`/`arm`
(previously probe ran only at boot). Rebuilt/reflashed SUCCESS; `status`
now shows `imu=ready(cal=yes addr=0x68)`, attitude ~0 deg level.

Altitude ceiling: hardcoded `kMaxAltitudeM = 1.52` (5 ft) school-demo limit.
Vertical acceleration (accel rotated to earth-up minus gravity) is integrated
with leak into an altitude estimate, zeroed at arm; above 1.52 m estimated,
thrust is cut until the estimate falls below 1.20 m. No barometer/ToF is
fitted, so this is an inertial estimate, not a measured altitude. Altitude
shows in serial `status` and on the web page (`/alt`, polled 2 Hz).
Rebuilt/reflashed SUCCESS; serial `alt=-0.00 m (ceil 1.52)` on the ground;
laptop Wi-Fi test: `/arm` OK (IMU now detected), `/set` OK, `/alt` OK,
`/disarm` OK.
