# ESP32-Drone Code Quality Audit — 2026-12-13

Scope: `Src/Main.cpp` (1,237 lines, single-file flight firmware), `platformio.ini`, `README.md`, `Docs/`. Method: full read of README + code structure, grep counts, build verification. No flight behaviour was changed in this pass; the firmware was built, not flashed.

## Naming conventions

| Path / symbol | Verdict |
|---|---|
| `ESP32-Drone/`, `Src/`, `Docs/`, `Include/` | ✅ Pascal-Kebab / Pascal directories |
| `Src/Main.cpp`, `Secrets.h`, `Docs/HardwareAudit.md` etc. | ✅ PascalCase files |
| `README.md`, `platformio.ini` | ✅ tool-mandated names |
| C++ functions/variables `camelCase` (`percentToDuty`, `readImuRawSample`, `wifi…` state) | ✅ |
| Constants `k`-prefixed (`kMaxBenchThrottlePercent`, `kMotorPins`, …), structs PascalCase (`ImuSample`) | ✅ consistent |
| Macros in `Secrets.h` (`ESPDRONE_AP_PASSWORD`) | ✅ |

Note: maintainer restructured `src/` → `Src/` and root docs → `Docs/` on 2026-12-13. PlatformIO's default `src/` expectation needs the explicit config below — that pairing (capitalised dirs + config) is the project convention now.

## Fixed in this pass

1. **Build was broken by the restructure:** `platformio.ini` had no `src_dir`, so PlatformIO looked in `src/` and built nothing. Added `[platformio] src_dir = Src` + `include_dir = Include`. Build: `pio run` SUCCESS (65.8% flash, 14.2% RAM).
2. **AP password in plaintext source (×2):** `kApPassword` definition plus a literal in the serial `help` text, and once in `README.md`. Moved to gitignored `Include/Secrets.h` (mode 600, `Secrets.h.example` template); code uses `ESPDRONE_AP_PASSWORD` (help text via macro concatenation); README now points at `Secrets.h`. **Caveat:** the old password remains in pre-restructure git history and in the board already flashed — it's a demo SoftAP credential; rotate it in `Secrets.h` if it is ever used beyond the bench.
3. **Dead constant removed:** `kApSsid` was defined but never used (boot SSID is generated as `LiteWing_<MAC>` into `apSsidStr`).
4. **Stale README paths:** `src/main.cpp` → `Src/Main.cpp`, doc links → `Docs/PinMapping.md` etc., project map updated.
5. **`.gitignore` expanded:** `Secrets.h`, `.vscode/`, `*.bak`, `*~` (existing `.pio/`, `build/`, `*.local` kept). Build artifacts (`.pio/`) removed after verification — regenerable.

## Good already (don't churn)

- Safety defaults are explicit and conservative: motors off until armed, bench cap, ramped outputs, link-loss/IMU-fail failsafes, hard altitude ceiling (`README.md` “Safety first” is the spec — read it before touching control code).
- Platform pinned (`espressif32@6.9.0`); only bundled-framework libraries used (no `lib_deps` to drift).
- Command parsing bounds-checks input; `sendAll`-style partial-write handling where streaming.

## Noted, deliberately not changed (would be overkill/risk for this scale)

- Longest functions: `handleCommand()` ≈165 lines, `pollUdpFrom()` ≈140, `setup()` ≈90. Splitting safety-critical parsing/control code now risks behaviour change for readability only — revisit only when adding packet features.
- 8 lines >120 chars, all inside the embedded web-controller HTML raw string — cosmetic, leave.
- Many globals / `String`-based command handling: normal for ESP32 Arduino bench firmware; not a rewrite candidate.
- No host-side tests for firmware logic (expected for on-device code; `Docs/TestResults.md` is the bench verification log).

## Config notes

- `upload_port` is intentionally unset in `platformio.ini` (README documents `--upload-port /dev/ttyUSB0`). This drone board is CP210x; the Desk-Bot board is CH340 — both enumerate as `/dev/ttyUSB0`, so flash the right binary to the right board.
