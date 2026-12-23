# Desktop robot arm v0.5 (lean ~$50 build + live QuestDB tracking)

A 4-joint desktop arm (base, shoulder, elbow, gripper) redesigned to cut ~$220 of shop/hardware bloat while adding **live real-angle position tracking to QuestDB**:
- **~$50 single Amazon cart:** 3× MG996R (4-pack), 1× SG90 (2-pack), 1× Waveshare ESP32-C6 DevKit, 1× 5 V 6 A brick with screw-terminal barrel adapter. Everything else uses parts/tools you already own (M3×12/M3×8, M2×6, 1000 µF cap, 10k resistors, jumper wire, soldering iron).
- **Direct ESP32-C6 LEDC PWM + 4× ADC1 pot-wiper feedback:** no PCA9685, no Wago assortment, no e-stop box. Popping the 4 bottom screws off each MG996R to tap 1 wire onto the potentiometer wiper streams **both commanded and real physical joint angles** at 50 Hz to **QuestDB** — and enables **zero-jump boot from any pose**.
- **Zero hacksaw / zero Zoro / zero steel balls / zero MDF:** 1-piece printed bridge blocks + M3×12 self-threading screws, flat PLA-on-PETG thrust glide ring, bolt-on slotted idler tower, printed gripper idler post, and a **164 mm weighted hollow ballast base** (`~224 cm³` walled bins holding ~2.2 lbs of HD nails/nuts, sealed with a 6× M3×8 screw-on ring lid).
- **Parametric CadQuery:** edit `arm.py`, run:
  `uv run --python 3.12 --with cadquery --with trimesh --with manifold3d --with networkx --with lxml python3 arm.py && python3 plates.py`

## Specs (verified with `assemble.py`, `limits.py`, and `cargo test`)

| | |
|---|---|
| Reach | **210 mm** max from shoulder axis (`L1 = 85 mm`, `LF = 45 mm`, `PAD_X = 125 mm`). Front half-ring IK reach: **117–190 mm** at `z = 25 mm`, **75.5–198.5 mm** at `z = 40 mm` |
| Payload | **~100 g** (shortened links + lighter all-plastic build cut static shoulder torque to ~0.35 N·m at 100 g, ~2.6× margin on spec MG996R) |
| Live telemetry | 50 Hz commanded + real pot-wiper joint angles over USB CSV and QuestDB ILP (`arm yaw=...,m_yaw=...,...`) |
| Speed | yaw 60°/s, shoulder & elbow 90°/s, discrete trapezoidal profile |
| Desk mount | Free-standing 164 mm weighted hollow ballast base (`~224 cm³` walled bins for ~2.2 lbs of nails/nuts) + screw-on `base_lid` (6× M3×8) |
| Fasteners | **28× M3×12**, **1× M3×8**, **12× M2×6** (plus servos' own ear/horn screws) — zero nuts, rods, washers, or M4 hardware |
| Filament | **~380 g** across 3 plates (supports OFF on every part) |

## What to buy (~$50 total, 1 Amazon cart)

See [bom/bom.csv](bom/bom.csv) for exact links and owned items:
1. **MG996R 180° servos** (4-pack, 1 spare) — $17.99
2. **SG90 180° micro servos** (2-pack, 1 spare) — $4.99
3. **Waveshare ESP32-C6-DEV-KIT-N8** — $13.99
4. **5 V 6 A power supply (5.5 × 2.1 mm)** with included female barrel screw-terminal adapter — ~$13

*(Already owned: 1000 µF cap, 8× 10 kΩ resistors, jumper/hookup wire, M3×12/M3×8, M2×6, soldering iron, calipers, multimeter, hex keys, PLA/PETG.)*

## Wiring (NO PCA9685)

```
5 V 6 A brick ──[female barrel screw terminal]──► soldered 5 V / GND bus + 1000 µF cap
                                                    ├──► red / brown of all 4 servos
                                                    └──► GND only ──► ESP32-C6 GND

ESP32-C6 (USB power ONLY — never connect servo +5 V to ESP32 3V3):
  LEDC PWM outputs (orange signal wires, 50 Hz 14-bit):
    GPIO18 → base (yaw)    GPIO19 → shoulder    GPIO20 → elbow    GPIO21 → gripper

  Pot-wiper real-angle feedback (1 wire per servo → 10k/10k divider to GND):
    servo wiper ──[10k]──┬──► GPIO0 (base) / GPIO1 (shoulder) / GPIO2 (elbow) / GPIO3 (gripper)
                         └──[10k]──► GND
```

- **Barrel jack safety:** Using a female 5.5 × 2.1 mm screw-terminal adapter means **no cord cutting** — and pulling the barrel plug is an instant hardware kill switch. (If you ever cut a DC cord, unplug the brick from the wall first, check `+`/`−` polarity with your multimeter, and insulate all splices.)
- **5-minute pot-wiper mod (per MG996R):** Remove the **4 bottom screws** (keep the top gearbox closed!), lift the bottom cap, tack 1 thin wire onto the **middle leg** of the internal potentiometer, route out the wire notch, and screw the cap back on. Practice on the 4th spare servo first. Verify max wiper voltage with your multimeter; the 10k/10k divider keeps every clone safe for ESP32-C6 ADC1.

## Print (`print/plates/`): supports OFF, 0.2 mm layers, elephant's-foot compensation ON

| Plate | Contents | Settings |
|---|---|---|
| `plate_1` | `fit_test` + `horn_shims` (~1 h) | 3 walls, 20% |
| `plate_2` | `base`, `turntable`, `idler_tower` | `base` 3–4 walls / 20% (**PLA**); `turntable` + `idler_tower` 4 walls / 20–40% |
| `plate_3` | `base_lid`, cheeks, `bridge_upper` (×2), `bridge_fore`, `palm`, `idler_post`, `idler_cap`, `gear_servo`, `gear_idler` | 4 walls / 40% (**PETG** preferred, PLA works too), Elephant's-foot comp ON *(optional: left cheeks, gears, idler_post 100%)* |

After printing:
- Drill out the 0.2 mm sacrificial bridge over `turntable`'s centre hole (7 mm bit or sharp knife).
- Print `plate_1` first, verify servo windows, horn pockets, and M3 self-threading fit, update parameters in `arm.py` if needed, then print plates 2 and 3.

## Assembly (M3×12, M3×8, M2×6 only)

1. **Centre all servos at 1500 µs** (bench mode `B,1` then `U,0..3,1500`) before fitting horns.
2. **Weighted base:** Fit the base MG996R on its posts (wires exit through the `+x` chute). Fill the two walled outer crescent bins with ~2 lbs of short steel nails or 3/8" hex nuts, drop `base_lid` over the thrust ring, and fasten with **6× M3×8**.
3. **Turntable:** Stack `horn_shims` in the underside pocket until the turntable rests firmly on the base's flat glide ring without hanging on the spline. Fasten the disc horn with **4× M2×6** (4 mm ceiling above pocket — tips never poke through). Lower onto the base spline and fit the centre horn screw.
4. **Shoulder + upper arm:** Mount the shoulder MG996R in the left tower. Fasten the horn to `upper_arm_left` with **4× M2×6** (tape over the 1 mm tips on the inner face), press onto the shoulder spline vertical, and tighten the centre horn screw with any normal screwdriver (the right idler tower isn't bolted on yet!).
5. **Upper arm bridges & right cheek:** Mount the elbow MG996R in `upper_arm_left`. Bolt both `bridge_upper` blocks between `upper_arm_left` and `upper_arm_right` with **8× M3×12** (the 4 screw heads on `upper_arm_right` sit flush inside counterbores).
6. **Bolt-on idler tower:** Fit `idler_tower` over `upper_arm_right`'s shoulder pivot (built-in 1 mm boss faces inward), drive **1× M3×12** from outside into `upper_arm_right`, slide `idler_tower` along its ±1.5 mm base slots until snug with free rotation, and lock down with **3× M3×12**.
7. **Forearm + palm:** Fasten the elbow horn to `forearm_left` (**4× M2×6**, tape inner tips), press onto the elbow spline at −90°, tighten horn screw. Bolt `bridge_fore` and `palm` between `forearm_left` and `forearm_right` with **8× M3×12** (bridge screws sit flush in `forearm_right`'s counterbores). Drive **1× M3×12** from outside `upper_arm_right` through `forearm_right`'s 1 mm integral boss for the elbow pivot.
8. **Gripper:** Fit the SG90 from below `palm`. Mount `gear_servo` with fingers closed at 1500 µs (use a spare M2×6 if the SG90's M2×4 horn screw is too short). Place `idler_post` on top of `palm`'s slot with **1× M3×12** from below, slide `gear_idler` onto `idler_post`, set mesh with a paper strip, tighten the bottom M3×12, and retain `gear_idler` on top with `idler_cap` + **1× M3×8**.

## Firmware & live QuestDB telemetry (Rust, `no_std`, ESP32-C6)

- **Stack:** `esp-hal ~1.2.2` + `esp-rtos` + Embassy + `qwp-embedded` on **ESP32-C6**.
- **Build & flash:** `WIFI_SSID=... WIFI_PASSWORD=... QUESTDB_ADDR=<host:9000> ./flash.sh [port]` (also auto-loads a local `.env` file if present).
- **Host tests:** `cargo test --lib --target x86_64-unknown-linux-gnu` (10 test suites covering pulse/duty mapping, joint & coupled limits, 400-command fuzzing, 10k IK round trips, non-reversing STOP, ADC zero-jump boot, recording/playback, bench mode, and QWP encoding).
- **QuestDB tables (streamed live over QWP):**
  - `arm_joints` (50 Hz): `device`, `cmd_yaw/sh/el/grip`, `real_yaw/sh/el/grip`, `tgt_yaw/sh/el/grip`, `stopped`
  - `health` (1 Hz): shared board/Wi-Fi/QWP health schema
- **Browser UI & HTTP control API:** Once connected to Wi-Fi, open `http://<board-ip>/` (check `espflash monitor` output for the IP). Endpoints:
  - `/` — slider UI + STOP + Park + Record/Play + XYZ IK move form (displays live commanded + real pot-wiper angles)
  - `/state` — JSON state snapshot
  - `/cmd?c=...` — commands: `J,yaw,sh,el,grip`, `P,x,y,z,grip`, `S`, `H`, `K`, `C,j,center_us,us_per_deg,dir`, `A,j,center_mv,mv_per_deg`, `B,1`/`B,0`, `U,j,us`
  - `/rec?on=1` / `/rec?on=0` / `/play`

## Repo layout

- `src/lib.rs` — pure-logic `no_std` core (kinematics, limits, motion planner, ADC decoding, command parser, web UI, QWP encoder, host tests)
- `src/bin/main.rs` — ESP32-C6 Embassy binary (LEDC PWM on `GPIO18–21`, ADC1 on `GPIO0–3`, Wi-Fi, SNTP, QWP sender, HTTP control server)
- `flash.sh` — build & flash helper (`espflash --chip esp32c6`)
- `arm.py`, `assemble.py`, `limits.py`, `limits.json`, `plates.py`, `render.py` — parametric CAD, collision check, limit sweep, plates, and renders
- `print/plates/` & `print/stl/` — ready-to-slice `.3mf` plates and `.stl` parts (supports OFF)
- `bom/bom.csv` & `bom/measurement_checks.csv` — ~$50 single-cart BOM and caliper/bench checks

## Coupled limits (enforced by firmware, from `limits.json`)

Base ±90°, shoulder 0–180°, elbow −140° to 0°, gripper 0–35°. Swept across gripper openings and yaw with a 5 mm desk margin:

| Shoulder | 0 | 5 | 10 | 15 | 20 | 25 | 30 | 35 | 40 | 45 | 50 | 55 | 60 | ≥65 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Elbow min | −40 | −50 | −60 | −70 | −80 | −90 | −105 | −105 | −110 | −125 | −135 | −135 | −135 | −140 |
