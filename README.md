# Robot Arm

A 4-DOF 3D-printed desktop robot arm controlled by an ESP32-C6 running `no_std` Rust (`esp-hal` + Embassy). It uses three MG996R servos (base, shoulder, elbow) and one SG90 micro servo (geared gripper), driven directly via ESP32-C6 LEDC PWM with optional internal potentiometer-wiper ADC feedback for live physical angle tracking, an embedded HTTP control UI, and QuestDB telemetry over QWP.

![Robot arm render](renders/view_01_hero.png)

## Specifications

| Parameter | Value |
|---|---|
| Degrees of freedom | 4 (base yaw, shoulder pitch, elbow pitch, parallel-gear gripper) |
| Link lengths | Upper arm `L1 = 85 mm`, forearm `LF = 45 mm`, fingertip reach `PAD_X = 125 mm` |
| Reach | `210 mm` max from shoulder axis; front half-ring IK reach `117–190 mm` at `z = 25 mm`, `75.5–198.5 mm` at `z = 40 mm` |
| Payload | ~`100 g` (~`0.35 N·m` static shoulder torque at full reach) |
| Joint limits | Base `±90°`, shoulder `0–180°`, elbow `−140°` to `0°`, gripper `0–35°` (plus coupled limits below) |
| Joint speeds | Yaw `60°/s`, shoulder & elbow `90°/s` (discrete trapezoidal profile) |
| Base footprint | `164 mm` (`6.5 in`) diameter; `4× 4.5 mm` floor mount holes (`116 × 56 mm` / `4.6 × 2.2 in`) bolted to a `16" × 12" × 1"` hardwood baseplate |
| Controller | Waveshare ESP32-C6-DEV-KIT-N8 (4× 14-bit LEDC PWM, 4× 12-bit ADC1, Wi-Fi) |
| Telemetry | `50 Hz` joint state (`arm_joints`) + `1 Hz` system metrics (`health`) to QuestDB via QWP |
| Printed filament | ~`415 g` total across 3 plates (`0.20 mm` layers, supports OFF) |

## Bill of Materials

See [bom/bom.csv](bom/bom.csv) for example product links.

### Electronics & Power

| Qty | Part | Purpose |
|---:|---|---|
| 3 | MG996R metal-gear 180° servo (with round `20.4 mm` disc horns & screws) | Base, shoulder, and elbow joints (buy a 4-pack for 1 spare) |
| 1 | SG90 180° micro servo (with horn & screws) | Gripper drive (drop-in upgrade: MG90S) |
| 1 | Waveshare ESP32-C6-DEV-KIT-N8 (USB-C, headers soldered) | PWM control, ADC pot feedback, Wi-Fi, HTTP UI, QuestDB telemetry |
| 1 | 5 V 6 A DC power supply (`5.5 × 2.1 mm` barrel plug) | Dedicated servo power rail |
| 1 | Female `5.5 × 2.1 mm` barrel-to-screw-terminal adapter | Servo power input (unplugging barrel acts as hardware kill switch) |
| 1 | `1000 µF` `10–16 V` electrolytic capacitor | Bulk decoupling across servo `+5 V` and `GND` rails |
| 8 | `10 kΩ` `1/4 W` resistors | 4× `10 kΩ / 10 kΩ` voltage dividers for pot-wiper ADC feedback (`GPIO0–3`) |
| 1 | Full-size Perma-Proto PCB (Adafruit `#1606`, `6.3" × 2.1"`, 60 columns) | Soldered `+5 V` / `GND` power rails, resistor dividers, and socketed ESP32-C6 |
| 12 | `2.54 mm` (`0.1"`) breakaway male header pins (`4× 3-pin`) | Pluggable headers for the 4 servo connectors |
| 4 | `2.54 mm` (`0.1"`) female header pins (`1× 4-pin` or `4× 1-pin`) | Pluggable headers for pot-wiper feedback wires |
| 2 | 16-pin `2.54 mm` female header sockets | Socketed ESP32-C6 mounting on Perma-Proto |
| 2 | `30 cm` `22 AWG` 3-pin JR servo extension cables (male-to-female) | Required reach for elbow MG996R and gripper SG90 |
| 1 set | `20–22 AWG` solid-core wire + `26–28 AWG` hookup wire | Power jumpers, signal runs under ESP32, internal pot-wiper taps |
| 1 | USB-C data cable | ESP32-C6 power, flashing, and serial monitor |
| 1 | Electrical tape (e.g. 3M Scotch Super 33+) | Insulate `M2×6` inner screw tips, secure servo extension joints, wrap wire splices |
| 1 | *(Optional)* 2-pin SPST toggle/rocker switch rated `≥ 10 A @ 12 V DC` | Inline `+5 V` servo power kill switch |

### Baseplate, Fasteners & Mechanical Hardware

All printed screw holes are sized for direct M3 self-threading (`2.65 mm` pilot) — no hex nuts, threaded rods, or metal washers are required.

| Qty | Part | Purpose |
|---:|---|---|
| 1 | `12" × 16" × 1"` edge-glued hardwood board (e.g. ProWood) | Heavy baseplate mounting both the arm and Perma-Proto PCB |
| 4 | `#8 × 3/4"` (or `#8 × 1"`) pan-head wood screws | Bolting `base` onto the `1"` hardwood board (`3/32"` pilot holes) |
| 4 | Self-adhesive felt furniture pads | Underside of hardwood board to protect desk surface |
| 4 | Small PCB spacers/washers + `#4` or `M3` wood screws | Mounting the Perma-Proto raised slightly off the hardwood |
| 22 | `M3 × 12 mm` machine screws | Upper bridges (8), forearm bridge (4), palm (4), `idler_tower` foot (3), shoulder pivot (1), elbow pivot (1), gripper `idler_post` (1) |
| 7 | `M3 × 8 mm` machine screws | `base_lid` (6), gripper `idler_cap` (1) |
| 12 | `M2 × 6 mm` self-tapping screws | Round disc horns for turntable (4), shoulder (4), elbow (4) — keep 1 spare for SG90 horn |
| 1 | *(Optional)* Thin rubber strip (bike inner tube / rubber band) | High-friction pads on the inner gripper fingertips |

### Filament & Tools

- **Filament:** ~`285 g` PLA (`plate_2`) + ~`130 g` PETG (`plate_3`) + ~`25 g` (`plate_1` fit test)
- **Tools:** 3D printer (`≥ 256 × 256 mm` bed for pre-arranged plates), soldering iron, multimeter, calipers, M2/M3 hex drivers, Phillips screwdriver, drill + `3/32"` bit (if mounting to wood)

## Printing

Ready-to-slice plates are in [print/plates/](print/plates/) and individual STLs are in [print/stl/](print/stl/). All parts print flat on `z = 0` with **supports OFF**, **`0.20 mm` layer height**, and **elephant's-foot compensation ON**.

| Plate | File | Parts | Recommended Filament & Settings |
|---|---|---|---|
| Plate 1 | [plate_1.3mf](print/plates/plate_1.3mf) | `fit_test`, `horn_shims` | PLA or PETG — 3 walls, 20% infill (print first to verify servo/screw fits) |
| Plate 2 | [plate_2.3mf](print/plates/plate_2.3mf) | `base`, `turntable`, `idler_tower` | PLA Basic — 4 walls, 20% Cross Hatch |
| Plate 3 | [plate_3.3mf](print/plates/plate_3.3mf) | `base_lid`, 4 cheeks, `bridge_upper` (×2), `bridge_fore`, `palm`, `idler_post`, `idler_cap`, `gear_servo`, `gear_idler` | PETG — 4 walls, 40% Cross Hatch |
| PCB sled | [pcb_mount.stl](print/stl/pcb_mount.stl) | `pcb_mount` (raised Adafruit `#1606` Perma-Proto sled) | PLA or PETG — 3–4 walls, 20% Cross Hatch |

To modify parameters in [arm.py](arm.py) and regenerate STLs, plates, limits, and renders:

```bash
uv run --python 3.12 --with cadquery --with trimesh --with manifold3d --with networkx --with lxml \
  python3 arm.py && python3 plates.py
```

## Assembly & Wiring

Full visual and step-by-step instructions — including the circuit schematic, perfboard layout, potentiometer-wiper tap, servo centering, and mechanical build — are in **[ASSEMBLY.md](ASSEMBLY.md)**.

## Firmware & Control

### Build & Flash

The firmware targets **ESP32-C6** (`riscv32imac-unknown-none-elf`) using `esp-hal`, `esp-rtos`, Embassy, and `qwp-embedded`.

```bash
# Pass credentials via env vars or a local gitignored .env file:
WIFI_SSID="your-ssid" WIFI_PASSWORD="your-pass" QUESTDB_ADDR="192.168.1.10:9000" ./flash.sh /dev/ttyACM0
```

Run host unit tests (kinematics, coupled limits, motion planner, ADC zero-jump boot, command parser, QWP encoding, 400-command fuzzer):

```bash
cargo test --lib --target x86_64-unknown-linux-gnu
```

### HTTP Control UI & API

Once connected to Wi-Fi, open `http://<board-ip>/` (printed over serial by `espflash monitor`):

- `/` — web UI with joint sliders, XYZ inverse-kinematics input, STOP, Park, Record/Play, and live commanded vs. measured angles
- `/state` — current state JSON snapshot
- `/cmd?c=<command>` — text command interface:
  - `J,yaw,sh,el,grip` — move to joint angles (deg)
  - `P,x,y,z,grip` — move to Cartesian coordinates (mm) via inverse kinematics
  - `S` — emergency stop (latched brake without reversing joints)
  - `H` — home / `K` — park
  - `B,1` / `B,0` — enable/disable raw bench mode
  - `U,j,us` — send raw pulse width (`µs`) to joint `j` (`0..3`) in bench mode
  - `C,j,center_us,us_per_deg,dir` — calibrate joint pulse mapping
  - `A,j,center_mv,mv_per_deg` — calibrate joint ADC pot feedback
- `/rec?on=1`, `/rec?on=0`, `/play` — record and replay trajectories

### QuestDB Telemetry (QWP)

- `arm_joints` (`50 Hz`): `device`, `cmd_yaw/sh/el/grip`, `real_yaw/sh/el/grip`, `tgt_yaw/sh/el/grip`, `stopped`
- `health` (`1 Hz`): Wi-Fi RSSI, channel, disconnects, heap free, ring buffer & QWP sender stats

### Coupled Joint Limits

Enforced in firmware from [limits.json](limits.json) (swept across yaw and gripper openings with a `5 mm` desk clearance margin):

| Shoulder (°) | 0 | 5 | 10 | 15 | 20 | 25 | 30 | 35 | 40 | 45 | 50 | 55 | 60 | ≥65 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Elbow min (°) | −40 | −50 | −60 | −70 | −80 | −90 | −105 | −105 | −110 | −125 | −135 | −135 | −135 | −140 |

## Repository Layout

- [ASSEMBLY.md](ASSEMBLY.md) — visual assembly guide, circuit diagram, perfboard wiring, calibration
- [arm.py](arm.py) — parametric CadQuery CAD model for all 15 parts
- [assemble.py](assemble.py) — pose assembly and `manifold3d` collision checker
- [limits.py](limits.py) / [limits.json](limits.json) — coupled joint-limit sweep and table
- [plates.py](plates.py) — 256 × 256 mm print-plate packager
- [render.py](render.py) — VTK render generator for documentation images
- [src/lib.rs](src/lib.rs) — `no_std` core (kinematics, limits, planner, ADC decoding, web UI, QWP encoder, host tests)
- [src/bin/main.rs](src/bin/main.rs) — ESP32-C6 Embassy firmware (`GPIO18–21` PWM, `GPIO0–3` ADC1, Wi-Fi, SNTP, QWP, HTTP)
- [src/bin/center.rs](src/bin/center.rs) / [center.sh](center.sh) — standalone no-Wi-Fi `1500 µs` bench-centering firmware
- [flash.sh](flash.sh) — build & flash script
- [bom/](bom/) — full BOM CSV and dimensional checks
- [print/](print/) — ready-to-slice `.3mf` plates and `.stl` parts
- [renders/](renders/) — assembly and overview renders
