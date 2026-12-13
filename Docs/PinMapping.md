# Pin Mapping — ESP32-Drone

Board: ESP32 DevKit V1 (30-pin), CP210x USB. Firmware constants live at the
top of `src/main.cpp`.

> Companion: `HardwareAudit.md` is the later, gate-based audit (battery
> verdicts, corrected diagrams, test gates G0–G8). Where the two differ,
> the audit wins.

## Motors (brushed, low-side MOSFET switching)

| Motor | Position (per wiring diagram) | ESP32 GPIO | MOSFET gate | Prop direction* |
|-------|-------------------------------|------------|-------------|-----------------|
| M1 | Front-right | GPIO12 | MOSFET 1 (IRLZ44N) | CCW |
| M2 | Back-right | GPIO13 | MOSFET 2 (IRLZ44N) | CW |
| M3 | Back-left | GPIO14 | MOSFET 3 (IRLZ44N) | CCW |
| M4 | Front-left | GPIO15 | MOSFET 4 (IRLZ44N) | CW |

* Direction is set by which motor wire goes to battery +, not by this
firmware. If a motor spins the wrong way on the bench, swap its two wires
(and make sure the prop fitted later matches the spin direction).

MOSFET wiring per the diagram:

- Gate (G) ← ESP32 GPIO above
- Drain (D) → motor negative (−)
- Source (S) → common GND (battery −, ESP32 GND)
- Motor positive (+) → battery + (1S LiPo, 3.7 V nominal)

IRLZ44N is a TO-220 part: looking at the flat front, pins are **G-D-S** left
to right, and the metal tab is internally connected to the **Drain**. Check
yours with a datasheet/multimeter before powering anything — a swapped D/S
or a tab touching a conductive carbon frame will ruin the day. Don't mix in
the SI2302 from the diagram; it's a much smaller part and these motors can
pull near its limit at stall.

## IMU — MPU6050 (I2C)

| MPU6050 pin | ESP32 pin | Notes |
|-------------|-----------|-------|
| VCC | 3V3 | Never 5 V |
| GND | GND | common ground everywhere |
| SCL | GPIO22 | firmware: `kI2cSclPin` |
| SDA | GPIO21 | firmware: `kI2cSdaPin` |
| AD0 | GND | selects address 0x68 (firmware expects 0x68) |

If your SCL/SDA wires physically land on different GPIOs, change
`kI2cSdaPin` / `kI2cSclPin` in `src/main.cpp`. The module's onboard pull-ups
are usually enough for a short bench lead; long leads may need external
4.7 kΩ pull-ups to 3V3.

## Power

- **Bench test (phase A):** ESP32 powered from USB 5 V. Battery powers the
  motors only. ESP32 GND, battery − and all MOSFET sources must be common.
- **Do not** feed the 1S LiPo (3.0–4.2 V) straight into the DevKit's 3V3 pin
  and expect regulation — the onboard LDO needs headroom above 3.3 V. The
  bare ESP32 chip tolerates 1S, the DevKit regulator board doesn't. Untethered
  flight power is a separate design step (proper 1S-capable board or regulator).

## Things the diagram is missing (fit these before battery-powered bench runs)

1. **Flyback diode across each brushed motor** — anode to motor −, cathode to
   motor +, e.g. SS14/1N5819. Brushed motors are inductive; without a diode
   the kickback spike goes through the MOSFET (and can reach the ESP32).
2. **Gate pull-down, 10 kΩ gate → GND, on every MOSFET.** GPIO12 is a boot
   strapping pin (must be low at reset for 3.3 V flash), and with a floating
   gate a motor can twitch or run during boot/reset/upload.
3. **Series gate resistor ~100 Ω** between GPIO and gate — tames ringing and
   protects the GPIO, cheap insurance.

## Onboard LED

GPIO2 (DevKit blue LED): **ON = armed**, OFF = disarmed. Glance at it before
reaching for the frame.
