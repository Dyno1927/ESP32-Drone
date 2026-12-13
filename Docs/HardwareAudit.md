# DIY ESP32 Quadcopter — Hardware Audit, Battery Selection & Flight Controller Plan

Date: 2026-12-11. Drone: X quad, ESP32 DevKit V1 (30-pin), MPU6050, 4× coreless
brushed motors, 4× IRLZ44N MOSFETs, 1S LiPo (planned), Wi-Fi phone control.

> ## ⚠️ Verdict up front
>
> **NOT APPROVED for battery connection or flight yet.** The assembled topology
> (common + rail, independent low-side MOSFET channels, common GND) is sound
> and worth preserving, but three must-fit items (flyback diodes, gate
> pull-downs, AD0 tie-down), an unmeasured motor-current budget, an unverified
> battery, and a not-yet-flown control stack stand between here and flight.
> The ESP32 is currently — correctly — powered by USB only, battery
> disconnected. This document is the gate list to change that, in order.

Status words used throughout:

- **Completed** — physically made, per your build notes (§3 of your spec).
- **Intended / unverified** — planned, not yet proven by measurement/test.
- **Must change / must add** — required before battery connection.
- **Preserve** — electrically appropriate as-is; do not redesign.

---

## 1. Complete hardware audit

### 1.1 What is actually built (preserve the topology)

| # | Connection | Status | Audit note |
|---|------------|--------|------------|
| 1 | All 4 motor (+) wires joined into one common positive rail → battery (+) | Completed (battery not yet connected) | **Preserve** concept. This rail + its return carry the *sum* of all motor currents — wire gauge, joints and the battery connector must be sized for the measured total (§3 gate G3), not per-motor current. |
| 2 | All 4 MOSFET Source pins joined into one common GND rail | Completed | **Preserve.** Textbook low-side switching star. Star must meet battery (−) and ESP32 GND at one point (§4 diagram). |
| 3 | Each motor (−) → its own MOSFET Drain, independent | Completed | **Preserve, do not combine.** Correct and required for independent PWM. |
| 4 | Each MOSFET Gate ← its own ESP32 GPIO (12/13/14/15) | Completed | **Preserve with conditions** — see §7 (GPIO12/15 strapping pins need the pull-downs in §6). |
| 5 | Battery + / − to the rails | Intended / unverified | Correct destination, but **do not connect** until §10 gates G0–G4 pass. |
| 6 | ESP32 GND → common GND rail | Completed/intended | **Preserve.** Mandatory: with USB powering the ESP32 and a separate motor battery, this ground bond is the only thing making gate signals meaningful to the MOSFETs. |
| 7 | ESP32 powered from USB (bench) | Completed, current practice | **Preserve for all bench work.** Raw 1S into VIN violates the DevKit LDO dropout (§1.4); raw 1S into 3V3 exceeds the ESP32's rated supply. Standalone power needs the boost stage in §4/§6. |
| 8 | MPU6050: VCC→3V3, GND→GND, SCL→GPIO22, SDA→GPIO21 | Listed in spec as connected; **unverified** | Last bench session the IMU was reported not yet wired and firmware saw no device. Treat as *to verify* at gate G2 (continuity + `WHO_AM_I` read), not as proven. Pins 21/22 themselves are the right choice (ESP32 I2C0 defaults, and the same pins Espressif's ESP-Drone ESPlane-FC-V1 uses). |
| 9 | MPU6050 AD0 **unconnected** | Must change | A floating AD0 can drift high → address flips 0x68↔0x69 at random. Our firmware expects 0x68. **Tie AD0→GND** (§6). |
| 10 | MPU6050 XDA/XCL unconnected | Completed | **Preserve.** Unconnected is correct when not daisy-chaining a second I2C device through the MPU6050's aux bus. |
| 11 | MPU6050 INT unconnected | Completed (for this firmware) | Fine for our polling driver. It becomes a problem only for the ESP-Drone port option (§8), whose newer code wants INT on GPIO14 — your M3 pin. Another point for the custom-firmware route. |
| 12 | Flyback diodes across motors | **Missing — must add** | Brushed motors are inductive; every PWM switch-off kicks energy back through the Drain node. Without diodes (§6, §5 diagram) you are relying on the MOSFET's avalanche rating and luck. |
| 13 | Gate pull-down resistors | **Missing — must add** | (§6, §7.) Fixes floating gates during boot/reset/USB events and makes GPIO12 safe at power-on. |
| 14 | Bulk decoupling on the motor rail + at ESP32/MPU | **Missing — must add** | (§4, §6.) Motor PWM current pulses will otherwise ride the rails and can brown-out the ESP32 or corrupt I2C. |
| 15 | MOSFET metal tab (internally = Drain) isolation | Unverified | TO-220 tab is at Drain potential (pulsing motor-negative). Insulate tabs and keep them off screws/frame/other tabs. Plastic ruler frame helps; adjacent tabs touching each other would short channels together. |
| 16 | Prop-to-motor direction matching (M1/M3 CCW, M2/M4 CW) | Intended / unverified | Electrically set by motor wire polarity; verify per-motor at gate G3 with the existing `test <n>` command, props off, then fit the matching CW/CCW props. A reversed motor with the wrong prop is a yaw-torque fault no firmware can fix. |

### 1.2 MOSFET audit — IRLZ44N at 3.3 V gate drive

Datasheet facts (Infineon IRLZ44N, see References):

- V(DSS) 55 V, I(D) 47 A **at T(C)=25 °C case temperature** — a silicon limit
  with perfect heatsinking, not a board-level continuous rating.
- Gate threshold V(GS)(th) 1.0–2.0 V. **Threshold is where the channel barely
  starts conducting — it is not an operating specification.**
- R(DS(on)) guaranteed maximum **0.025 Ω at V(GS)=5 V** and **0.035 Ω at
  V(GS)=4 V** (headline typical 0.022 Ω). **There is no guaranteed R(DS(on))
  at 3.3 V** — only a normalized graph trend. This is the single most
  important caveat about running these from ESP32 GPIOs.

Consequences, honestly stated:

- At 3.3 V the part *will* enhance (3.3 V > 2.0 V max threshold, with the
  ~100 Ω series resistor dropping essentially nothing across the 10 kΩ
  pull-down: V(GS) ≈ 3.27 V — see §5). ESP-Drone's own reference boards and
  the LiteWing board both run logic-level MOSFETs from 3.3 V-class MCUs, so
  the approach is proven in this exact application class.
- But conduction loss at 3.3 V is **unmeasured until you measure it**.
  Planning table P = I²·R (executed calculation; 0.025/0.035 Ω are the
  datasheet maxima above, 0.07 Ω is an illustrative "3.3 V drive performs
  poorly" placeholder, **not** a datasheet value):

  | Motor current | R=0.025 Ω | R=0.035 Ω | R=0.070 Ω (if poor) |
  |---|---|---|---|
  | 1 A | 0.03 W | 0.04 W | 0.07 W |
  | 2 A | 0.10 W | 0.14 W | 0.28 W |
  | 3 A | 0.23 W | 0.32 W | 0.63 W |
  | 5 A | 0.62 W | 0.88 W | 1.75 W |

  At hover-class currents (unknown until G3 measures them) this is very
  likely a non-issue in free air; at stall currents it becomes a heater.
  **Measure, don't argue:** at gate duty 100%, one motor running, measure
  V(DS) across the MOSFET and motor current I → R(eff) = V(DS)/I at real
  3.3 V drive, P = V(DS)·I, plus case temperature after 30 s. Gate G3
  criteria: if a channel dissipates ≳1 W at its *operating* (loaded) current
  or runs touch-hot (>~60 °C case rise), replace that MOSFET type with one
  whose R(DS(on)) is **guaranteed at V(GS)=2.5–3.3 V** (criteria-based
  selection — judge any candidate by its datasheet table at 3.3 V, not by
  "logic level" marketing). Until measured, the IRLZ44N choice is
  *preserved, conditionally*.

- Switching loss at our 20 kHz PWM is expected to be small next to
  conduction loss for these motors (gate charge is tens of nC; average gate
  drive current at 20 kHz is sub-mA). The existing 20 kHz / 10-bit LEDC
  setup stays.
- Clone/remarked TO-220s are common in this ecosystem. The V(DS) measurement
  above doubles as a per-part sanity check — a dud clone shows up as an
  absurd R(eff). Keep one spare per channel position in mind for the parts list.

### 1.3 Power distribution audit

- Topology (single + rail, single GND star, low-side switches) is correct.
  The audit concerns are sizing and protection, not architecture:
  - **Wire/joint sizing**: rails carry ΣI(motors). At 10 A total, even
    0.1 Ω of loop resistance drops 1 V — the drone would brown out exactly
    when it needs thrust. Keep rail leads short, soldered, and (after G3
    measurement) of a gauge whose drop at ΣI(max) is ≪0.2 V. Inspect every
    hand-soldered joint in the two rails; a cold joint here is a flight-ending
    fault.
  - **Connectors**: the battery connector is in the ΣI path and on small
    pouch cells is very often the weakest link. Identify the exact connector
    (type/pitch/pin count) and look up *its* continuous per-pin rating —
    do not assume a micro connector passes a quad's total current. Upgrade
    path (XT30-class) is in §6, decided by G3 numbers.
  - **Voltage sag / brownout**: pouch-pack internal resistance × ΣI drops
    the rail under load. The ESP32 must ride through motor-start transients
    (bulk capacitance §4 + USB/boost separation), and firmware gets a
    calibrated low-voltage cutoff (§9) instead of discovering empty-pack
    behavior mid-flight.
  - **Protection**: inspect each cell (swelling, punctures, lead damage) —
    a swollen or dented pouch is retired, full stop. Charge only with a
    proper 1S CC/CV LiPo charger, storage-charge to ~3.7–3.8 V/cell for
    shelf life, charge on a fireproof surface, never leave charging
    unattended. Never series/parallel your three dissimilar packs.
  - **Frame**: ruler flex feeds vibration straight into the MPU6050. Mount
    the IMU rigidly, near the CG, axes aligned to the frame (document which
    way is forward in firmware), and expect gentler PID gains than a stiff
    carbon frame would allow.

### 1.4 ESP32 standalone power (DevKit V1 reality check)

- The DevKit's onboard AMS1117-3.3 needs ≥ ~4.4–4.6 V at VIN (dropout
  1.1–1.3 V guaranteed max 1.3 V). A 1S pack gives 4.2 V full → 3.0 V empty:
  **VIN direct from 1S never regulates properly.**
- Feeding 1S into the 3V3 pin bypasses the LDO the wrong way: 4.2 V exceeds
  the ESP32's 3.6 V operating maximum, and back-feeding a regulator output
  is bad practice regardless.
- **Corrected approach (§4):** a regulated boost stage, 1S input → 5.0 V
  output → DevKit 5V/VIN pin, ESP32 on USB unplugged in flight. Sizing
  example (planning assumption stated, measure your board's real draw with a
  USB meter): 0.5 A at 5 V, 85% efficiency ⇒ input current 0.70 A at full
  pack, 0.79 A at 3.7 V, 0.98 A at 3.0 V (executed calculation). Pick the
  boost for ≥1.5× the measured worst-case (Wi-Fi TX peaks) output current,
  and re-check glide-through at pack-empty voltage.

---

## 2. Assessment of all three batteries

Method: printed labels cross-checked against cell size physics, using an
*assumed* LiPo pouch energy-density band of 350–650 Wh/L purely as a
plausibility fence (executed calculation). Model numbers read as nominal
pouch dims (thickness×width×length mm): 602040 ≈ 4.8 cm³, 402030 ≈ 2.4 cm³.

| Pack | Printed | Implied Wh (at 3.7 V) | Implied density | Plausible capacity in that volume (350–650 Wh/L, assumed) | Discharge ≤? |
|------|---------|----------------------|-----------------|--------------------------------------------------------------|--------------|
| B1 yellow HCY 602040 | 4000 mAh | 14.8 Wh | **3083 Wh/L** | ~454–843 mAh | Unknown |
| B2 blue HCY 402030P | 200 mAh | 0.74 Wh | 308 Wh/L | ~227–422 mAh | Unknown |
| B3 silver HCY 602040P | 800 mAh, "25C" | 2.96 Wh | 617 Wh/L | ~454–843 mAh | 25C claimed |

- **B1 (yellow, "4000 mAh") — label is physically impossible.** 3083 Wh/L is
  roughly 5× the top of the assumed band; no LiPo pouch of this volume holds
  14.8 Wh. The cell is almost certainly a ~450–840 mAh-class pouch like B3
  with a fabricated capacity figure — which poisons every other number on
  the label too, including any implied discharge ability. **Rejected.** Do
  not use it to power this quad, and do not use its printed numbers anywhere.
- **B2 (blue, 200 mAh) — label plausible, pack impractical.** 308 Wh/L sits
  inside the fence, so 200 mAh is believable. But required C-rate is brutal
  at quad currents (executed): even **4 A total = 20C, 8 A = 40C, 12 A = 60C**
  sustained, with unknown rating and unknown condition. Runtime would be
  minutes at best *if* the cell could deliver it. **Rejected for flight**
  unless G3 measurements show total average draw ≤ ~2 A *and* a verified
  continuous rating covers it — not expected for a 4-motor quad. A bench
  supply, not an unknown-C pouch, is the right source for single-motor tests.
- **B3 (silver, 800 mAh "25C") — plausible but optimistic, unverified.**
  617 Wh/L is at the top edge of the assumed fence, so the true capacity is
  likely at or somewhat below 800 mAh (plan with ≤800, verify by discharge
  test if an analyzer is available). "800 mAh × 25C = 20 A" is arithmetic,
  not evidence: it assumes the 25C is *continuous* (not burst), genuine,
  and still true of this aged cell, that the leads/connector pass 20 A, and
  that internal resistance keeps sag acceptable. **Provisional candidate
  only** — §3 lists its promotion gates.

All three: record rest voltage before any use (healthy 1S ≈ 3.7–4.2 V;
anything <3.0 V, swollen, or damaged = retire, do not charge). Store at
storage charge, charge only with a proper 1S charger, never parallel the
three packs, never charge unattended.

---

## 3. Recommended battery selection (conditional)

**Sole flight candidate: Battery 3 (silver 602040P), subject to every gate
below. Batteries 1 and 2 are rejected for flight on this quad.**

Required-total-C table for B3 (executed): 800 mAh ⇒ 4 A = 5C, 8 A = 10C,
12 A = 15C, 16 A = 20C, 20 A = 25C.

Promotion criteria for B3 (all must pass; sources are measurements, G3/G4 in §10):

1. Exact marking re-read from the label (model/polarity), cell undamaged,
   rest voltage sane, no swelling.
2. Connector identified and its manufacturer continuous rating ≥ measured
   total continuous current with margin — the connector, not the cell
   label, is often the binding constraint at 10 A+.
3. Measured demand (G3): per-motor loaded operating current and ΣI at
   take-off-class throttle. Planning rule for a school build until proven
   otherwise: keep measured ΣI(continuous, hover) ≤ ~50% of B3's *proven*
   continuous capability. If 20 A continuous were proven, that means
   designing around ≤10 A average — a conservative margin, deliberately.
4. Sag test (G4/G5): rail voltage at full bench throttle stays comfortably
   above the boost converter's dropout (ESP32 must not brown out at motor
   transients) and the pack is not getting hot or ballooning.
5. Flight-time sanity: t = usable capacity / average current. Use a
   *measured* capacity if available, else assume ≤80% of the 800 mAh label
   (≤640 mAh) for planning low-voltage cutoffs — and land on voltage (§9),
   not on a timer guess.

If B3 fails any gate, the fix is a known-brand 1S pack sized from the G3
numbers (capacity ≥ measured ΣI(avg) × desired minutes ÷ usable fraction,
continuous C ≥ ΣI(peak)/capacity with the same margin rule) — not B1 or B2.

---

## 4. Corrected power-distribution diagram

Bench mode (now) and flight mode (after gates) share the same rails; only
the ESP32's source changes. One star ground point, at the battery (−) entry.

```
 BENCH MODE (gate G2/G3)                     FLIGHT MODE (after G4/G5 pass)

 [Bench PSU 3.7V, current-limited]           [B3 silver 1S LiPo]
        | +                                        | +
        v                                          v
   [main switch]                            [main switch]
        |                                          |
        +----------> (+) MOTOR RAIL <--------------+---- [rated connector in leg]
                     |  |  |  |
                     M1+ M2+ M3+ M4+        Bulk cap 470-1000 uF (low-ESR)
                     |  |  |  |              across rail at entry, + to rail,
                     (each motor -)         - to GND star
                     |  |  |  |
                     D1 D2 D3 D4  (MOSFET Drains, independent)
                     |  |  |  |
   [PSU -] ----------+--+--+--+--(-) GND STAR POINT
                     |     |     |
              MOSFET Sources  ESP32 GND
                              (+ boost-converter GND in flight mode)

 [USB 5V] --> ESP32 DevKit 5V/VIN            [Boost 1S->5V] --> ESP32 5V/VIN
              (USB unplugged in flight;            (boost input across battery,
               never parallel-feed,                output capped, gnd to star)
               see note)
```

Notes:

- In bench mode the limit comes from the PSU current limit — this is your
  fuse while learning the motors' appetites. In flight mode there is no
  fuse to save a short; joints and routing hygiene are the protection,
  which is why G0 continuity/solder inspection precedes any pack connection.
- Bulk capacitance lives at the power entry (470–1000 µF low-ESR electrolytic
  or polymer, voltage rating ≥10 V for headroom — a sizing *starting point*;
  confirm by rail ripple/sag on a scope or meter at G5). Add 100 nF ceramic
  across the ESP32's 3V3–GND pins at the board and at the MPU6050 module.
- Boost output feeds the DevKit **5V/VIN** pin only. USB must be unplugged
  when flying on the boost (no paralleled 5 V sources, no back-feeding a USB
  host port). Bench mode: boost off/disconnected, USB only.
- Battery-voltage sensing (new, §6): divider from (+) rail to an ADC1 pin
  (GPIO34/35/36/39 are input-only ADC1 — perfect, no conflict with motors),
  e.g. 100 kΩ/47 kΩ gives 1.34 V at the ADC at 4.2 V pack, 0.96 V at 3.0 V,
  ~29 µA standby draw (executed). Calibrate the counts-to-volts mapping
  against a multimeter at G5; ESP32 ADCs are not precision instruments.

---

## 5. Corrected motor / MOSFET / ESP32 wiring diagram

One channel shown in full (×4, identical except GPIO/direction):

```
                        (diode: cathode to +, anode to -)
 Battery (+) rail -----+---------------------------- motor (+)
                       |<|  SS14 / SS34 flyback     |
                       |    (fit tight across      motor (-)
                       |     the motor)             |
                       +----------------------------+---- Drain (D)
 ESP32 GPIO --[100 Ω]--+-- Gate (G)                     |
                       |                               MOSFET
                       +--[10 kΩ]--+                   IRLZ44N
                                   |                   Source (S)
 GND star -------------------------+--------------- (S)---+
```

| Channel | Motor pos. | Rotation* | ESP32 GPIO | MOSFET | Drain → | Gate ← |
|---------|-----------|-----------|-----------|--------|---------|--------|
| M1 | Front-right | CCW | GPIO12 | Q1 IRLZ44N | M1 (−) | GPIO12 via 100 Ω |
| M2 | Back-right | CW | GPIO13 | Q2 IRLZ44N | M2 (−) | GPIO13 via 100 Ω |
| M3 | Back-left | CCW | GPIO14 | Q3 IRLZ44N | M3 (−) | GPIO14 via 100 Ω |
| M4 | Front-left | CW | GPIO15 | Q4 IRLZ44N | M4 (−) | GPIO15 via 100 Ω |

\* Rotation is set by motor wire polarity into the (+) rail / Drain pair.
Verify each at G3 (props off) and swap that motor's two wires if wrong;
props must then match the verified spin.

IMU section (unchanged pins, one correction):

```
 ESP32 3V3 ---- VCC        ESP32 GPIO22 ---- SCL
 ESP32 GND ---- GND        ESP32 GPIO21 ---- SDA
 ESP32 GND ---- AD0   <-- MUST ADD (tie low: deterministic 0x68)
                 XDA/XCL unconnected (correct)
                 INT unconnected (correct for polling firmware)
```

---

## 6. Additional components required

| Item | Qty | Specification criteria | Why / gate |
|------|-----|------------------------|------------|
| Schottky flyback diode (SS14-class; SS34/3 A if G3 shows >1 A stall) | 4 | V(RRM) ≥ 40 V class; current ≥ measured motor stall with margin; cathode→motor(+), anode→motor(−)/Drain, leads short | **Must add before battery.** Clamps inductive kickback at switch-off. |
| Gate pull-down resistor 10 kΩ | 4 | Gate→Source (GND), on the gate side of the series resistor | **Must add.** Deterministic off at boot/reset; makes GPIO12 safe (§7). |
| Gate series resistor ~100 Ω | 4 | GPIO→gate node | Strongly recommended: tames ringing, limits GPIO transient current into gate capacitance. |
| AD0 tie to GND | 1 wire | 0 Ω link MPU6050 AD0→GND | **Must add.** Deterministic I2C address 0x68. |
| Bulk capacitor, motor rail | 1 | 470–1000 µF low-ESR, ≥10 V, at power entry (§4) | **Must add.** Absorbs PWM current pulses, reduces sag/brownout. |
| Ceramic decoupling 100 nF | 3–4 | ESP32 3V3–GND at board; MPU6050 VCC–GND at module | Keeps I2C and ADC quiet next to motor noise. |
| 1S→5 V boost converter module | 1 | Input range covering 3.0–4.2 V; output 5.0 V rated ≥1.5× *measured* ESP32+Wi-Fi peak draw | **Required for standalone flight.** Never VIN/3V3 direct from 1S (§1.4). |
| Battery divider resistors | 2 | e.g. 100 kΩ + 47 kΩ to GPIO35 (ADC1) | Enables firmware low-voltage warning/cutoff (§9). Calibrate counts↔volts at G5. |
| Main power switch | 1 | Rated for measured ΣI(continuous) | Flight safety + storage; bench PSU switch does not count in flight mode. |
| Battery connector (identify, maybe upgrade) | 1 set | Manufacturer continuous rating ≥ G3-measured ΣI with margin; XT30-class if the stock micro connector fails this | The silent bottleneck on many pouch packs (§1.3). Decide from measurements. |
| 1S LiPo charger (CC/CV, 4.2 V) | 1 | Purpose-built 1S balance/CC-CV charger | Never charge from USB/board pins. Fireproof surface, attended. |
| Bench PSU (current-limited, ~4 V) | 1 (test gear) | Adjustable current limit — your G3 safety fuse | Measure motors on the PSU long before trusting a pouch pack. |
| Multimeter + USB current meter (test gear) | — | — | Continuity/pinout (G0), V(DS)/I MOSFET check (G3), real ESP32 draw for boost sizing. |
| Spare MOSFETs + diodes | 4 + 4 | Same as above | School-build attrition is real; a cooked channel shouldn't end the project. |
| Heat-shrink, motor/rail wire of adequate gauge | — | Sized from G3 ΣI | Joint protection and rail drop (§1.3). |

---

## 7. ESP32 GPIO compatibility assessment

Current assignment: M1=12, M2=13, M3=14, M4=15; I2C 21/22; LED GPIO2.

| GPIO | Strapping role (ESP32 datasheet / esptool boot-mode docs) | Effect in this build | Verdict |
|------|------------------------------------------------------------|------------------------|---------|
| **GPIO12 (MTDI)** | High at reset ⇒ flash (VDD_SDIO) voltage 1.8 V instead of default 3.3 V; internal pull-down (unconnected = low = 3.3 V). With 3.3 V flash, high can brown out the flash and prevent boot/flashing. Espressif's own ESP-Drone FC-V1 notes warn about IO12-triggered flash-voltage switching. | Gate load is capacitive with a 10 kΩ pull-down once §6 is fitted ⇒ firmly low at reset, flash stays 3.3 V. Without the pull-down the gate node floats — small leakage/noise could in principle lift MTDI. | **Keep only with 10 kΩ pull-down fitted**, and prove it: 20 cold boots/resets at G2 with zero boot failures. Alternative if you'll ever port ESP-Drone: move M1 to GPIO25 (FC-V1's MOT_4) and cure the eFuse flash-voltage fix they recommend. |
| **GPIO13** | No strapping function (HSPI MOSI). Normal output. | — | Keep. |
| **GPIO14** | No strapping function (HSPI CLK). Normal output. (Note: ESP-Drone's FC-V1 wants GPIO14 as MPU6050 INT — conflict noted in §8.) | — | Keep for custom firmware. |
| **GPIO15 (MTDO)** | Low at reset ⇒ ROM boot messages silenced; internal pull-up (unconnected = high = messages on). Boot itself proceeds either way. | With pull-down fitted, boot log is silenced — harmless (our firmware logs after boot over the same UART from `Serial.begin`). Without pull-down, internal pull-up holds it high at reset ⇒ normal logs, gate floats only until firmware drives it low within milliseconds of boot. | **Keep** (with pull-down). Know that a "silent" boot ≠ dead board on this pin. |
| GPIO2 (onboard LED) | Strapping (with GPIO0 selects download mode); ignored in normal boot. Must be low/floating only *for flashing* — DevKit auto-reset handles this; our firmware drives it after boot. | LED = armed indicator (existing firmware). | Keep. |
| GPIO21/22 | I2C0 default pins. | Match firmware and ESP-Drone FC-V1. | Keep. |

**Bottom line:** the current pin map is electrically workable *conditional on
the pull-downs*, and it matches the already-assembled harness and the
already-flashed, hardware-verified bench firmware. Rewiring to
25/26/27/32-class free outputs is a legitimate phase-2 tidiness/portability
move (and would align with ESP-Drone FC-V1 motor pins 4/33/32/25), but it is
not required for safety once §6 is fitted — don't churn solder joints for it
now. GPIO5 stays avoided (strapping), GPIO34–39 are input-only (reserved
above for the battery ADC), GPIO16/17 avoided (PSRAM pins on WROVER modules).

---

## 8. Firmware compatibility assessment

Question: can stock ESP-Drone or stock LiteWing firmware drive *this*
hardware (DevKit V1, motors on 12–15, MPU6050 on 21/22, DevKit power, no
battery divider yet)?

| Option | Basis | Compatibility with your hardware | Verdict |
|--------|-------|----------------------------------|---------|
| **ESP-Drone (Espressif, ESP-IDF)** | Flight-proven Crazyflie-derived stack; brushed coreless motors (716/720 options), MPU6050, Wi-Fi UDP phone control — conceptually exactly this drone class. Default `esp32` target = ESPlane-FC-V1 board. | **Not drop-in.** FC-V1 pinout: motors GPIO4/33/32/25, MPU INT→GPIO14, battery ADC GPIO35 = VBAT/2. Your harness: motors 12/13/14/15, no INT line, no divider, DevKit regulator vs their board power design. Newer code on FC-V1 additionally wants the GPIO14 INT jumper and warns about IO12 flash-voltage switching (eFuse fix available). Porting = rewire 4 gate leads + INT conflict with your M3 + fit divider + ESP-IDF toolchain + board-config work in an older codebase. | Viable fallback and the best *reference* for CRTP packets/PID defaults. Not the primary path. |
| **LiteWing stock firmware (CircuitDigest)** | Modified Crazyflie/ESP-Drone stack (ESP-IDF), built for their ESP32-**S3** board: MPU6050 on GPIO10/11, S3 pinout, TP4056 + SPX3819 low-dropout power design, 720 motors, MOSFET+diode+pulldown channels. | **Incompatible binary/source board.** Different SoC, different pins, different power tree. Their firmware (incl. the web flasher) targets their PCB, not a DevKit V1. | No. |
| **LiteWing mobile app** | App-store listing: "based on the CRTP protocol from Crazyflie and ESP-Drone", supports ESP-Drone-compatible builds over Wi-Fi. Community ESP-Drone handheld implementations document UDP port **2399** — treat as a lead, not a guarantee. | **Potentially compatible with custom firmware** that implements the matching CRTP-over-UDP subset (SoftAP + commander packets + failsafe). Compatibility must be *proven* by capturing the app's traffic against a motors-inhibited build (G6), not assumed from store copy. | Target for phase B — verify by capture before promising it. |
| **Custom firmware (extend existing phase A)** | Our PlatformIO/Arduino bench firmware: already builds, flashes (hash-verified), and runs on *this* board with *these* pins; serial safety supervisor (arm-gated, 60% cap, ramp, auto-disarm) hardware-verified. | **Compatible by construction.** Remaining work is adding IMU attitude → PID/mixing → Wi-Fi/CRTP → battery monitoring in gated phases (§9), each bench-verifiable before flight. Cost: we own PID tuning for a flexy ruler frame. | **Recommended primary path.** |

Brushless-ESC warning (your §9 point): ESP-Drone/LiteWing are brushed-MOSFET
firmwares, so no ESC-protocol mismatch arises there — the incompatibilities
above are pinout/board/power, not motor-drive protocol. (Betaflight-style
firmwares would be the ESC-protocol dead end; not considered.)

---

## 9. Complete firmware architecture (custom path)

Existing phase A code is the foundation; nothing below flashes to the drone
until its gate (§10) passes. Principal modules:

| Module | Builds on | Adds |
|--------|-----------|------|
| `Motors` | Existing LEDC 20 kHz/10-bit, per-motor channels, ramp + arm state | Deadband compensation learned at G3 (minimum flying duty per motor); flight output clamp set from G3/G5 current data (not a guessed 100%); per-motor test commands retained in bench builds, compiled out/locked in flight builds. |
| `Imu` | Existing register driver (WHO_AM_I, ±2 g/±500 dps, DLPF, 200 Hz class poll) | Probe 0x68 then 0x69 (belt-and-braces even with AD0 tied); gyro bias from still calibration + accel level offsets (existing `calibrate`), persisted optionally in NVS; **arm inhibited unless IMU healthy and calibration fresh**; ranges revisited after vibration data (bench ±2 g/±500 dps may clip in flight — G6 compares). |
| `Attitude` | Raw gyro+accel | Complementary filter: integrate gyro, correct with accel gravity vector (time constant ~0.5–1 s starting point, tuned at G6). Roll/pitch absolute; **yaw is gyro-only and drifts** (no compass fitted) ⇒ yaw *rate damping / heading-rate hold*, not absolute heading hold. State this limitation to users. |
| `Control` (PID) | Attitude, fixed-rate task | Roll & pitch: angle outer loop → rate inner loop (P+gyro-D), yaw: rate P(+I) only. Anti-windup (clamp integral), output clamp with throttle headroom preserved, gains tuned restrained (G6) — ruler flex means start soft. Loop target 250 Hz with measured jitter logged at G6; Wi-Fi/serial never block the control tick. |
| `Mixer` (X) | PID outputs | Below. Signs are *verified at G6* (props off, frame restrained), not trusted from paper. |
| `Link` (Wi-Fi) | New | SoftAP hotspot (config-constant SSID/pass, e.g. LiteWing-style `LiteWing_XXXX` pattern), UDP server, CRTP-subset commander parsing **after G6 packet capture** defines the exact packet layout the app sends (throttle/pitch/roll/yaw, arm/disarm, emergency). No valid packet ⇒ failsafe state machine (below). |
| `Battery` | New divider (§4/§6) | ADC1 (GPIO35) sampled ~10 Hz, median-filtered, counts→volts calibrated at G5 against a multimeter. Configurable thresholds with hysteresis: warn ≈3.5 V, land/cutoff set from G5 sag data (loaded volts lie — calibrate the cutoff against *loaded* flight-like drain on the bench, not rest voltage). |
| `Safety` (supervisor) | Existing arm/disarm/auto-disarm | States DISARMED → ARMED( bench) → FLYING. Inhibits: IMU fail, calibration stale/moving, tilt >~30° at arm, low battery, link silence >timeout. LED (GPIO2) + serial/USB telemetry mirror state. Watchdog on control task; any module fault ⇒ motors 0. |
| `Telemetry` | Serial now, UDP later | Bench: existing serial console. Flight: minimal CRTP log packets if the captured protocol supports them; never at control-loop expense. |

X-mixer (sign convention: **+pitch = nose-up command, +roll = right-roll
command, +yaw = nose-left/CCW command**; T = throttle, all terms in duty %):

| Motor | Position (spin) | Duty |
|-------|-----------------|------|
| M1 | Front-right (CCW) | T − pitch − roll − yaw |
| M2 | Back-right (CW) | T + pitch − roll + yaw |
| M3 | Back-left (CCW) | T + pitch + roll − yaw |
| M4 | Front-left (CW) | T − pitch + roll + yaw |

Derivation check: nose-up needs rear (M2/M3) up, front (M1/M4) down ⇒
pitch signs as shown. Roll-right needs left (M3/M4) up, right (M1/M2) down.
Yaw-CCW needs CW-rotor thrust (M2/M4) up, CCW-rotor thrust (M1/M3) down
(reaction torque). Mixer output is clamped [0, flight-cap] with priority to
keeping the throttle term (saturating PID terms first). **G6 verifies every
sign physically** — a sign error here is a crash, not a bug report.

Failsafe policy (decide once, document in README): link silence >500 ms ⇒
level the craft and hold throttle decaying over ~2 s; >2 s total silence or
low-battery cutoff ⇒ disarm (motors 0). For a school/indoor ruler quad this
"descend-then-cut" is kinder than instant cut at altitude and safer than
holding throttle forever. Emergency packet / `estop` ⇒ immediate 0.

Phasing (each phase = bench-verifiable, motors-inhibited where noted):

- **B1 IMU/attitude**: complementary filter + `imu stream` upgrade, still
  serial-only, motors unchanged. Gate: tilted-frame pitch/roll track a
  protractor/phone level within a few degrees, static.
- **B2 Control bench**: PID+mixer computed live, outputs only *reported*
  (serial) or applied props-off with frame restrained. Gate: tilt the frame,
  correct motors speed up/slow down per mixer table, every axis.
- **B3 Wi-Fi/CRTP**: SoftAP + UDP, motors inhibited until G6 capture proves
  app packets; then arm/throttle via app, props off. Gate: app drives
  `test`-equivalent commands, link-loss failsafe fires on demand.
- **B4 Battery**: divider + thresholds calibrated. Gate: meter-vs-firmware
  volts agree ±0.1 V across 3.0–4.2 V (bench supply sweep).
- **B5 Flight**: props on, restrained → tethered hops → free flight per §10 G7/G8.

---

## 10. Safe step-by-step testing procedure (gates — do not skip)

General rules for every gate: props **off** until G7 says otherwise; battery
disconnected until G4 says otherwise; ESP32 on USB (bench PSU for motors at
G3); one change at a time; photograph wiring before/after each change.

| Gate | Actions | Pass criteria (all must hold) | Abort / fix if |
|------|---------|-------------------------------|----------------|
| **G0 — Paper & continuity (unpowered)** | Compare harness to §5 photo-by-photo. Multimeter: no shorts rail↔GND; each MOSFET pinout verified G-D-S front-view (diode-test/body-diode sanity per datasheet); Drain tabs isolated from each other/frame/screws; tug-test every rail joint; cell inspection (no swelling/damage) + rest voltages recorded. | Pinout proven per channel; rails clean; B3 rest ≈3.7–4.2 V (record it). | Any short, unknown pin, swollen cell ⇒ fix/retire before proceeding. |
| **G1 — Fit must-adds** | Solder flyback diodes (cathode→(+)), 10 kΩ pull-downs, ~100 Ω gate resistors, AD0→GND, bulk cap + ceramics (§4/§6). Re-inspect joints, heat-shrink. | Visual/checklist pass; no new shorts; MOSFET tab insulation confirmed. | — |
| **G2 — USB-only intelligence** | ESP32 on USB, motors unpowered. Existing bench firmware: 20 cold boots/resets (GPIO12/15 behaviour) all boot clean; wire MPU6050, expect `imu MPU6050 ready (WHO_AM_I ok)`, `calibrate` still+level, `imu` ≈1 g on Z level, pitch/roll respond to tilt; `imu stream` 2 min no I2C errors. | 20/20 boots; IMU sane and stable. (This also retires the earlier "IMU not wired" unknown.) | Boot failures ⇒ check GPIO12 pull-down. No IMU ⇒ SCL/SDA swap, AD0, VCC=3V3 checklist (§5). |
| **G3 — Single-motor electricals (PSU, props off)** | Bench PSU 3.7 V, current limit low first (start ~1 A/channel). One motor at a time (`arm`, `test n`, then stepped `m<n>`): record current vs duty (25/50/75/100%), spin direction vs table, deadband; MOSFET V(DS) at 100% ⇒ R(eff), case temp @30 s. Short pulses only near stall-class current — a stalled coreless motor cooks fast. | Every motor spins correct direction; currents recorded; MOSFET loss ≲1 W and case not touch-hot at operating duty; no diode/MOSFET distress. Compute ΣI(figures for §3). | Wrong direction ⇒ swap that motor's wires. Hot MOSFET ⇒ §1.2 replacement criteria. PSU limit tripping at low duty ⇒ short/stall investigation, stop. |
| **G4 — Battery promotion (B3 only)** | Re-read B3 marking; identify connector + look up its continuous rating vs G3 ΣI; optional analyzer capacity/IR discharge at low C; load-sag check (motors props-off at G3-class throttle on B3, rail volts + pack temp vs PSU baseline). | §3 criteria 1–4 all pass with numbers written down. | Any fail ⇒ B3 rejected; procure a known-brand pack sized from G3 data. B1/B2 stay rejected regardless. |
| **G5 — All-motors ground run** | B3 (if promoted) or PSU: all four at stepped throttle, props off. Watch ΣI, rail sag, ESP32 stability (USB-powered, then boost-powered trial with USB unplugged), MOSFET/cell temps, diode/MOSFET behaviour. Fit+calibrate battery divider (bench-supply sweep 3.0–4.2 V vs firmware reading). | No brownouts/resets; temps sane; pack voltage under load stays above boost dropout with margin; fuel gauge ±0.1 V. | Brownout ⇒ bulk cap/connector/wire resistance hunt. Hot pack ⇒ stop, capacity/IR reality vs label. |
| **G6 — Control & link bench (props off / restrained)** | Flash B1–B3 builds in order (§9). Restrained frame: tilt/pull each axis, verify mixer motor deltas vs table; capture LiteWing app UDP (Wireshark/`tcpdump` on the hotspot), implement CRTP subset; app arm/throttle with props off; force link loss (airplane mode) ⇒ failsafe timing as designed. | Signs all correct; app control proven props-off; failsafe fires on demand; IMU-fail and low-batt inhibits proven by provoking them. | Any sign error ⇒ fix mixer/firmware, retest. No app packets matching expectations ⇒ protocol work continues, no props. |
| **G7 — Tethered first hops (props ON)** | Open indoor space, soft floor, spotter with battery/USB kill, restraining tether/held frame first: throttle ramp to lightening, PID P-gain sanity, yaw drift check, 10 s hovers ≤1 m. Battery freshly charged, voltage logged per hop. | Stable-enough hover, predictable yaw/roll response, controlled landings, pack temps normal. | sustained oscillation ⇒ gains down, retest tethered. Flyaway/drift ⇒ kill, review mixer signs & CG/IMU alignment — do not chase with sticks. |
| **G8 — Free flight (school demo)** | Short flights, land at warn threshold, log volts/currents/temps, inspect motors/MOSFETs/cells after. Update `README.md` with final gains, cutoffs and limits that resulted. | Repeatable controlled flight; documented limits respected. | Any thermal/electrical distress ⇒ back to G5 with data. |

**Standing abort conditions (any gate):** smell/heat/smoke, swelling,
uncommanded motor motion, repeated ESP32 resets under load, I2C errors in
flight builds, or a battery below 3.0 V resting after a run (retire/charge
carefully per LiPo practice — investigate before next use).

---

## References (accessed 2026-12-11)

- Infineon IRLZ44N datasheet — V(DSS) 55 V, R(DS(on)) table at V(GS)=5 V/4 V,
  V(GS)(th) 1–2 V: https://www.infineon.com/assets/row/public/documents/24/49/infineon-irlz44n-datasheet-en.pdf
- Espressif ESP-Drone hardware reference (supported boards, FC-V1 pinout,
  GPIO14 INT + IO12 flash-voltage notes, 716/720 brushed motors, 300 mAh 1S kit):
  https://docs.espressif.com/projects/espressif-esp-drone/en/latest/hardware.html
- Espressif esptool boot-mode-selection (GPIO12 flash voltage, GPIO15 boot
  log, internal pull states): https://docs.espressif.com/projects/esptool/en/latest/esp32/advanced-topics/boot-mode-selection.html
- LiteWing wiki — ESP32-S3 board, MPU6050 on GPIO10/11, CRTP-over-UDP,
  MOSFET+diode+pulldown channels, 1S 20C+ battery guidance, SPX3819/TP4056
  power design: https://circuitdigest.com/wiki/litewing
- LiteWing app store listings — CRTP/Crazyflie/ESP-Drone-family protocol:
  https://play.google.com/store/apps/details?id=com.litewing.controller
- AMS1117 datasheet (dropout guaranteed max 1.3 V):
  http://www.advanced-monolithic.com/pdf/ds1117.pdf

*Companion docs: `PinMapping.md` (wire-level map), `README.md` (build/flash/
serial bench usage), `TestResults.md` (phase A hardware verification log).
Where this audit and `PinMapping.md` differ, this audit — being later and
gate-based — wins; PinMapping's "fit before battery" list is §6 here.*
