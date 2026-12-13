# ESP32-Drone

I'm building a small quadcopter for a school project: an ESP32 DevKit V1, an
MPU6050 IMU, four brushed motors switched by IRLZ44N MOSFETs off a 1S LiPo,
in a custom frame. The end goal is LiteWing app control over Wi-Fi — but
nobody flies a first build on vibes, so this repo starts with the boring,
important part: **phase A bench firmware** that proves every motor and the
IMU over USB serial before any flight code exists.

> Note: this is a school project that was vibe-coded with AI assistance.
> Treat it as a bench/learning project, not flight-ready software — read
> Safety first below before powering anything.

## ⚠️ Safety first

- **Props off for everything in this phase.** No exceptions, no "just a quick
  spin to check" with a prop on.
- Motors are off at boot and stay off until you arm. Built-in LED **on =
  armed**.
- Throttle is hard-capped at **60%** in `Src/Main.cpp`
  (`kMaxBenchThrottlePercent`). Raise it only with props off and a reason.
- `disarm` / `estop` cuts power instantly. If motors are commanded and no
  serial command arrives for 10 s, the drone auto-disarms (`ping` resets
  that timer).
- Fit the flyback diodes, gate pull-downs and gate resistors listed in
  [PinMapping.md](Docs/PinMapping.md) before battery-powered runs. The wiring
  diagram alone will eventually kill a MOSFET.
- Bench power: ESP32 from **USB**, battery to the motors only, common GND.
  Don't feed a 1S LiPo into the DevKit 3V3 pin expecting regulation.

## Hardware

| Part | Notes |
|------|-------|
| ESP32 DevKit V1 (30-pin) | CP210x USB-serial, `/dev/ttyUSB0` on my laptop |
| MPU6050 | I2C, address 0x68, SDA=GPIO21 / SCL=GPIO22 — see [PinMapping.md](Docs/PinMapping.md) |
| 4× IRLZ44N | logic-level N-MOSFET, low-side switching (details in PinMapping) |
| 4× brushed coreless motors | 20 kHz PWM from GPIO12/13/14/15 |
| 1S 3.7 V LiPo | motors only during bench tests |

## Build, flash, talk to it

Toolchain is PlatformIO Core (I installed it user-locally with
`uv tool install platformio` — no sudo, no global pip):

```sh
cd ~/Projects/ESP32-Drone
pio run                                   # build only
pio run -t upload                         # flash (props off, battery disconnected)
pio run -t monitor                        # serial console @ 115200
# if upload can't find the board:  pio run -t upload --upload-port /dev/ttyUSB0
```

## Serial commands (phase A)

| Command | What it does |
|---------|--------------|
| `help` | list commands |
| `status` | armed state + per-motor target/output |
| `ping` | liveness + uptime (also resets the auto-disarm timer) |
| `arm` | enable motors (still off until a throttle command) |
| `disarm` / `stop` / `estop` | instant motor cut |
| `test 1` … `test 4` | **start here:** spin one motor at 25% for 3 s, then stop |
| `m1 25` … `m4 25` | set one motor (0–60%) |
| `throttle 30` | all four motors together (0–60%) |
| `imu` | one sample: accel, gyro, temp, pitch/roll |
| `imu stream` | toggle continuous samples every 100 ms |
| `calibrate` | re-zero IMU offsets (disarmed, level, don't touch it for ~2 s) |

Outputs ramp up at 100%/s instead of slamming on, so a typo doesn't mean a
instant full-60% hit.

## My bench test order

1. Wiring fitted per [PinMapping.md](Docs/PinMapping.md) (diodes + pull-downs!),
   props **off**, ESP32 on USB, battery connected for motors, common GND.
2. `status` — disarmed, all outputs 0%. `imu` — sane gravity on Z (~±1 g,
   sign depends on orientation), gyro near 0 after boot calibration.
3. `arm`, then `test 1`, `test 2`, `test 3`, `test 4` one at a time. Check
   each motor actually spins, roughly similar speed, and in the direction
   the diagram claims (M1/M3 CCW, M2/M4 CW). Wrong direction = swap that
   motor's wires.
4. `throttle 20`, then walk up slowly while watching motor temps and
   MOSFET temps. Touch nothing.
5. `disarm`. Only then touch the frame.

## Troubleshooting

- **"imu NOT FOUND" at boot:** motor test still works (that's deliberate —
  isolate faults). Check MPU6050 VCC (3V3 only), GND, and that SCL/SDA
  aren't swapped. AD0 must be at GND for address 0x68.
- **Motor doesn't spin:** small coreless motors have a deadband — try 30%+
  on the bench (props off). Then check gate resistor/pull-down fitted,
  MOSFET G-D-S order, and battery − continuity to every source pin.
- **Motor spins during upload/reset:** stop, battery off. A gate pull-down
  (10 kΩ to GND) is missing — GPIO12 in particular is a boot strapping pin.
- **Board won't upload / "failed to connect":** hold BOOT while flashing,
  confirm `--upload-port /dev/ttyUSB0`, and make sure nothing is holding
  GPIO12 high at reset.

## Flight firmware (current `Src/Main.cpp`)

- IMU: MPU6050 (probes 0x68/0x69 — tie AD0→GND for a fixed 0x68), calibration,
  complementary roll/pitch attitude, gyro yaw.
- Control: PID roll/pitch/yaw + X-mixer, 250 Hz loop, arm-gated, ground
  throttle cut, link-loss failsafe (1.5 s), IMU-fail disarm.
- Ceiling: hardcoded 1.52 m (5 ft) estimated-altitude cut (`kMaxAltitudeM`;
  IMU vertical integration zeroed at arm, releases below 1.20 m estimate).
  No barometer/ToF fitted, so this is an inertial estimate — keep the
  school demo low regardless.
- Wi-Fi: SoftAP `LiteWing_<MAC>` (generated at boot) , password in `Include/Secrets.h` (gitignored), at AP IP
  **192.168.43.42** (the hardcoded LiteWing/ESP-Drone client URI), UDP drone port **2390** (2399 also
  listened on) — CRTP commander + link-echo packets with ESP-Drone 1-byte
  checksum (LiteWing/ESP-Drone family), or text
  `ARM`/`DISARM`/`ESTOP`/`PING`/`SET <t% roll pitch yawrate>`.
  Serial `sticks ...` does the same on USB.
- Web controller: `http://192.168.43.42/` in any phone browser (joystick pad,
  throttle/yaw sliders, ARM/DISARM) — no app install. The LiteWing app still
  fails to link: captured traffic shows it setting up CRTP logging (port 5)
  blocks and TOC-style handshakes this firmware deliberately doesn't emulate;
  the browser controller is the supported phone path.
- Battery: divider→GPIO35 reading shown in `status`/`volt`; cutoff enforced
  only after fitting the divider + setting `kBatteryDividerFitted=true`.
- Bench commands still work armed, in manual mode: `test <1-4>`, `m<n> <0-60>`,
  `throttle <0-60>` (60% cap).
- Not yet hardware-verified: IMU readout (not detected on the bench —
  wire per `Docs/PinMapping.md`, VCC=3V3 only), motor currents/directions
  (battery disconnected), app packet compatibility (capture first, props off).

## Project map

- `platformio.ini` — esp32dev + Arduino @ espressif32 6.9.0, monitor 115200
- `Src/Main.cpp` — bench firmware: safe motor PWM, serial commands, MPU6050
- `Docs/PinMapping.md` — every wire, plus the parts the diagram forgot
- `Docs/HardwareAudit.md` — full pre-flight audit: battery verdicts, corrected
  diagrams, ESP-Drone/LiteWing compatibility, firmware architecture, test gates
- `Docs/TestResults.md` — phase A build/flash/serial verification log
- `Include/Secrets.h` — local AP password (gitignored; see `Secrets.h.example`)
