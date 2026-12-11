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
