# Assembly & Wiring Instructions

Build in this order so you don't have to disassemble anything:
1. [Printed parts & fit check](#1-printed-parts--prep)
2. [Potentiometer wiper mod (optional)](#2-potentiometer-wiper-mod-optional)
3. [Circuit diagram & perfboard wiring](#3-circuit-diagram--perfboard-wiring)
4. [Flash firmware & center servos at 1500 µs](#4-flash-firmware--center-servos-1500-µs)
5. [Mechanical assembly](#5-mechanical-assembly)
6. [Calibration & first test](#6-calibration--first-test)

---

## 1. Printed Parts & Prep

![All printed parts](renders/view_10_parts.png)

1. Print [plate_1.3mf](print/plates/plate_1.3mf) (`fit_test` + `horn_shims`) first. Test-fit an MG996R body, SG90 body, round `20.4 mm` disc horn, and an `M3 × 12` self-threading screw before printing Plates 2 and 3. Adjust constants at the top of [arm.py](arm.py) if your servo clones differ.
   ![Fit test block](renders/view_11_fit_test.png)
2. Print [plate_2.3mf](print/plates/plate_2.3mf) (PLA Basic: `base`, `turntable`, `idler_tower`) and [plate_3.3mf](print/plates/plate_3.3mf) (PETG: `base_lid`, arm cheeks, bridges, `palm`, gears, `idler_post`, `idler_cap`).
3. **Turntable cleanup:** Poke or drill out the `0.2 mm` sacrificial bridge covering `turntable`'s center screw hole (a `7 mm` drill bit or craft knife works cleanly).

---

## 2. Potentiometer Wiper Mod (Optional)

Each servo contains an internal rotary potentiometer coupled to its output shaft. Tapping 1 thin wire onto its middle pin lets the ESP32-C6 read the real physical joint angle (`50 Hz` QuestDB telemetry + zero-jump boot from any pose). If you skip this mod, leave `GPIO0–3` unconnected — the firmware falls back to a staggered soft-start.

**Per MG996R (practice on your spare servo first):**
1. Remove the **4 bottom case screws** only — **keep the top gearbox cover closed** so the gears stay in place.
2. Lift off the bottom plastic cap to expose the small PCB and the 3 legs of the internal potentiometer.
3. Solder 1 thin hookup wire (~`26–28 AWG`) to the **middle leg (wiper)** of the potentiometer.
4. Route the wire out alongside the existing 3-wire servo cable notch.
5. Reinstall the bottom cap and 4 screws.
6. *(Recommended)* Power the servo at `5 V` on the bench and measure the wiper wire voltage to `GND` across full rotation with a multimeter (typically `~0.5–4.5 V`). The `10 kΩ / 10 kΩ` divider cuts this in half for the ESP32-C6 ADC.

---

## 3. Circuit Diagram & Perfboard Wiring

### Pin Mapping

| Joint | Index | Servo | PWM Output (Orange) | Pot-Wiper ADC Input (via 10k/10k divider) |
|---|---:|---|---|---|
| Base (yaw) | `0` | MG996R | `GPIO18` | `GPIO0` |
| Shoulder | `1` | MG996R | `GPIO19` | `GPIO1` |
| Elbow | `2` | MG996R | `GPIO20` | `GPIO2` |
| Gripper | `3` | SG90 | `GPIO21` | `GPIO3` |

### Complete Schematic

> **Important:** Power the ESP32-C6 from **USB-C only**. Share **`GND`** between the servo power bus and the ESP32-C6, and **never connect the servo `+5 V` rail to the ESP32-C6**.

```text
  5 V 6 A Power Brick
  (unplugging barrel = instant hardware kill switch)
        │
  ┌─────┴──────┐
  │ Female     │   [optional ≥6A switch]
  │ Barrel (+) ├───[  /  ]───┬─────────┬─────────┬─────────┬─────────┐
  │ Adapter    │             │ +       │         │         │         │
  │        (-) ├───┐      [1000µF]   (Red)     (Red)     (Red)     (Red)
  └────────────┘   │         │ -     Base     Shoulder   Elbow    Gripper
                   │         │      MG996R     MG996R    MG996R    SG90
                   ▼         ▼      (Brown)   (Brown)   (Brown)   (Brown)
  ═══════════════ GND RAIL ════════════╩═════════╩═════════╩═════════╩═════
                   │                                                │
                   │ (GND ONLY — no +5V to ESP32)                   │
                   ▼                                                │
        ┌─────────────────────┐                                     │
 USB-C ─┤   ESP32-C6 DevKit   │                                     │
 (power)│                     │  Orange PWM signal wires (direct):  │
        │  GPIO18 ────────────┼────► Base (yaw) orange              │
        │  GPIO19 ────────────┼────► Shoulder orange                │
        │  GPIO20 ────────────┼────► Elbow orange                   │
        │  GPIO21 ────────────┼────► Gripper orange                 │
        │                     │                                     │
        │  GPIO0  ◄───────────┼───┬──[10k]── Base pot wiper         │
        │                     │  [10k]──► GND                       │
        │  GPIO1  ◄───────────┼───┬──[10k]── Shoulder pot wiper     │
        │                     │  [10k]──► GND                       │
        │  GPIO2  ◄───────────┼───┬──[10k]── Elbow pot wiper        │
        │                     │  [10k]──► GND                       │
        │  GPIO3  ◄───────────┼───┬──[10k]── Gripper pot wiper      │
        │                     │  [10k]──► GND                       │
        └─────────────────────┘                                     │
                                                                    ▼
                                                (all 4 divider bottom legs
                                                 tie to the GND rail)
```

### Perfboard / Perma-Proto Layout

Use soldered perfboard — a **60-column full-size Perma-Proto** (`6.3" × 2.1"` / `160 × 55 mm`, e.g. Adafruit `#1606`) gives generous room between servo plugs, resistor dividers, and a socketed ESP32-C6. Do not use a solderless breadboard; peak servo current (`4–6 A`) will melt breadboard clips.

- **Split top & bottom power rails (no bare reinforcing wire needed):** Feed `+5 V` and `GND` from the barrel adapter to **both** the top `+`/`−` rails and the bottom `+`/`−` rails (2 wires to top, 2 wires to bottom), putting 2 servos on the top rails and 2 servos on the bottom rails. That halves the peak current per rail without needing extra bus wire. Check rail continuity end-to-end with your multimeter in case your board splits at column 30.
- **Capacitor polarity:** Long leg (`+`) to `+5 V`, striped side (`−`) to `GND`.
- **Servo header pinout:** Standard 3-pin servo connectors put **`+5 V` in the middle**: `Brown (GND)` · `Red (+5 V)` · `Orange (Signal)`. Solder four 3-pin male headers upright with 1–2 empty columns between plugs so factory servo connectors slide on and off easily.

```text
  TOP RAILS (2 wires from barrel adapter to top rails, 2 wires to bottom rails):
  (+) ══[+5V barrel]══[+ 1000µF]═══╦═══════╦═══════════════════════════════ (NO wire to ESP32!)
  (-) ══[GND barrel]══[- 1000µF]═╦═╬═════╦═╬═══════════╦═════════╦═════╦══► ESP32 GND
                                 │ │     │ │           │         │     │
  Cols 1–6    Cols 8–18 (2 servos)   Cols 21–33 (2 divs)   Cols 40–55 (ESP32-C6)
  ┌────────┐  ┌───────────────────┐  ┌──────────────────┐  ┌────────────────────┐
  │ Barrel │  │ TOP (a–e):        │  │ TOP (a–e):       │  │ ESP32-C6 in 2x16   │
  │ wires  │  │ [B][R][O] [B][R][O]  │ W0─[10k]┬ W1─[10k]┬ │ female sockets     │◄ USB-C
  │ + cap  │  │  Base      Shoulder  │  GP0◄───┴  GP1◄───┴ │                    │  off right
  │ (+ opt │  │  O→GP18    O→GP19 │  │   (bottom 10k→(-))  │ Route flat jumpers │  edge
  │ switch)│  │ ───────── center gap ───────────────────   │ cleanly underneath │
  │        │  │  O→GP20    O→GP21 │  │   (bottom 10k→(-))  │ before plugging    │
  │        │  │  Elbow     Gripper│  │  GP2◄───┬  GP3◄───┬ │ ESP32-C6 in!       │
  │        │  │ [B][R][O] [B][R][O]  │ W2─[10k]┴ W3─[10k]┴ └────────────────────┘
  └────────┘  └───────────────────┘  └──────────────────┘
  BOTTOM RAILS:                  │ │           │         │
  (-) ══[GND barrel]═══════════╦═╬═╩═══╦═══════╩═════════╩═════════════════
  (+) ══[+5V barrel]═══════════╩═╬═════╩═══════════════════════════════════ (NO wire to ESP32!)
                                 (Elbow & Gripper +5V)
```

### Pre-Power Safety Checks

Before plugging in the ESP32-C6 or the 5 V brick:
1. **Continuity check:** Confirm `+5 V` and `GND` rails are **not shorted**.
2. **Isolation check:** Confirm **no** ESP32 socket pin has continuity to the `+5 V` rail.
3. **Brick voltage check:** Measure the 5 V brick at the barrel screw terminal (`+5.0 V`, correct polarity).
4. **Capacitor check:** Confirm the striped side (`−`) is on `GND`.
5. Plug in the 5 V brick (ESP32 still unplugged) and verify `+5.0 V` on the middle (`Red`) pin of all four 3-pin headers.

---

## 4. Center All 4 Servos (`1500 µs`)

Center every servo **before** mounting any horns so mechanical stops match firmware joint limits. A standalone centering binary ([src/bin/center.rs](src/bin/center.rs)) is included — **no Wi-Fi or `.env` needed**:

```bash
./center.sh /dev/ttyACM0
```

It runs a brief **`1300 → 1700 → 1500 µs` wiggle** on boot (and whenever you press the ESP32-C6 **BOOT** button) then holds **`GPIO18`, `GPIO19`, `GPIO20`, and `GPIO21`** at an exact `50 Hz / 1500 µs` pulse (and prints live `GPIO0–3` ADC millivolts once per second over USB serial):

1. Using either your soldered Perma-Proto **or a quick 1-servo breadboard hookup** (`5 V` brick `+`/`−` → servo Red/Brown, shared `GND` → ESP32 `GND`, servo Orange → `GPIO18`), plug in each servo **one at a time** (horns unattached).
2. Watch the servo wiggle and snap to dead center (`1500/20000 us` in serial monitor; tap **BOOT** on the ESP32-C6 after swapping servos to re-wiggle and verify).
3. Unplug `5 V` before disconnecting each servo, and avoid twisting the shafts while assembling.

*(Once the arm is built and wired, flash the full Wi-Fi + HTTP + QuestDB firmware with `./flash.sh /dev/ttyACM0`.)*

---

## 5. Mechanical Assembly

![Exploded assembly overview](renders/view_09_exploded.png)

> **Build tips learned on hardware (read first):**
> - **Always orient MG996R servos by the metal output shaft, not the wire!** Some MG996R clones exit the wire on the *same* end as the metal shaft rather than the far end. On shoulder and elbow, the servo body sits on the outside in open air so the wire clears the tower regardless of which end it exits.
> - **Omit rubber grommets AND brass eyelets** from the MG996R bags. If the stock ear screws are too skinny for the `2.7 mm` pilot holes, use **`M3 × 8`** machine screws instead (a swipe of soap or chapstick on the threads cuts PLA threading torque in half; avoid ball-end Allen keys).
> - **Round disc horn mounting (`4× M2 × 6`):** drop the **flat face into the pocket** so the **raised spline hub sticks OUT** toward the servo. Pre-run an `M2 × 6` through the 4 chosen horn holes off the part first so the screw slides freely through the horn and pulls it flat. On PETG (`upper_arm_left`, `forearm_left`), poke tiny `1–2 mm` starter dimples with a pushpin/craft knife through the horn holes first.
> - **Center shaft screw:** always use the **short blunt-tip machine screw** from the MG996R bag (or an `M3 × 6`/`M3 × 8`), never a pointy self-tapping screw.
> - **Bridge block screw lengths:** the blind holes in `bridge_upper` / `bridge_fore` are `8.5 mm` deep, and the counterbored right cheeks (`upper_arm_right`, `forearm_right`) have only `2.4 mm` of wall behind the recess (`10.9 mm` total depth) — use **`M3 × 10`** (or **`M3 × 8`**) on the counterbored right cheeks (and on the left side if `M3 × 12` bottoms out).

### Step 1 — Base & Hardwood Board Mounting

![Base open view](renders/view_base_open.png)

Mount `base` onto the `16" × 12" × 1"` hardwood baseplate (see layout below), then install the base servo and cover ring:

1. **Mount `base` to the hardwood:** Position `base` at **`6.0"` from the right edge, `4.0"` from the back edge**, rotated **`~55°`** so the `18 mm` (`−x`) rear cable chute aims straight at the back-left Perma-Proto corner. Mark the `4× 4.5 mm` floor holes (`4.6" × 2.2"` spacing), drill **`3/32"` pilot holes ~`5/8"` deep**, and drive **`4× #8 × 3/4"` (or `#8 × 1"`) pan-head wood screws** by hand so you don't crack the PLA floor. Stick `4×` felt pads on the underside of the board. *(Building without drilling yet? Leave `turntable` and `base_lid` off `base` so the 4 floor holes stay open until you're ready to drill.)*
2. **Mount base servo:** Seat the base MG996R onto the internal mounting posts with the **metal output shaft centered in the circular base** (shaft pointing UP). Fasten with **`4× M3 × 8`** (or stock MG996R ear screws if they bite snugly) — omit the black rubber grommets and brass eyelets.
3. **Route base wire:** Either curve the base servo cable inside the `84 mm` cavity out the rear `18 mm` (`−x`) chute (zero wires out the front), or exit straight out the narrow `10 mm` (`+x`) chute with an extension if preferred.
4. **Install `base_lid` BEFORE mounting `turntable`!**
   > **Important:** `base_lid`'s inner hole (`104.8 mm`) fits over `base`'s thrust ring (`104 mm`) and is **smaller than `turntable` (`124 mm`)**, so `base_lid` cannot drop over `turntable` once `turntable` is mounted. Drop `base_lid` onto `base` now (either fasten it with **`6× M3 × 8`** now and fish the remaining 3 servo cables through the `18 × 24 mm` chute tunnel, or leave the screws loose until the cables are routed — just make sure `base_lid` is already sitting on `base` before Step 2!).

#### Recommended `16" × 12"` hardwood board layout (`91%` pickup zone on wood)

Place the board in **landscape (`16"` wide × `12"` deep)** with the **full-size Perma-Proto (`6.3" × 2.1"`) tucked into the back-left corner** (`0.25"` from edges) and the **base centered `6.0"` from the right edge (`10.0"` from left) and `4.0"` from the back edge (`8.0"` clear in front)**. Rotate `base` **`~55°`** so its `18 mm` rear cable chute points directly at the Perma-Proto (`~0.9"` gap between chute and PCB — the base servo shaft is centered, so `turntable` still faces straight forward).

![3D board layout render](renders/view_board_layout.png)

![Top-down board layout render](renders/view_board_top.png)

```text
                       BACK EDGE (16" / 406 mm)
       USB-C ──┐          ┌── 5V brick
               │          │
     ┌─────────┴──────────┴─────────────────────────────────────────────┐
     │ ┌────────────────────────┐                 0.8"                  │
     │ │ Full-Size Perma-Proto  │   0.9"      ╭───────────╮             │ 2.1"
     │ │    (6.3" × 2.1")       │◄─────────╭──╯ -x chute  ╰──╮          │
     │ │ ESP32-C6 │ Servos/Divs │         ╱    (all 4 wires)  ╲         │
     │ └────────────────────────┘        │   Base (6.5" OD)    │        │
     │             10.0"                 │  center: 6.0" from  │  6.0"  │ 12"
     │◄─────────────────────────────────►│  right, 4.0" back   │◄──────►│ (305 mm)
     │                                    ╲ 4x #8 wood screws ╱         │
     │                                     ╰──╮ (4.6"×2.2") ╭─╯         │
     │                                        ╰─────────────╯           │
     │                            · · · · · · · · · · · · · · · · ·     │
     │                          ·                                   ·   │
     │     8.0" clear          ·      Arm pickup workspace (green)   ·  │
     │      in front          ·       91% of 180° ring on wood!       · │
     │                                                                  │
     └──────────────────────────────────────────────────────────────────┘
                       FRONT EDGE (faces you)
```

*(Mirror left/right if you prefer the Perma-Proto in the back-right corner — back-left keeps it on the same side as the shoulder/elbow servo towers.)*

**Cable lengths with the chute aimed at the Perma-Proto (`~0.9"` gap):**

| Servo | Estimated run | Stock lead | Extension needed? |
|---|---:|---:|---|
| Base MG996R (looped inside → `-x` chute) | `~17 cm` | `30 cm` | No (`+13 cm` spare) |
| Shoulder MG996R | `~22 cm` | `30 cm` | No (`+8 cm` spare) |
| Elbow MG996R | `~33 cm` | `30 cm` | **Yes — 1× `30 cm` 22 AWG** (`60 cm` total) |
| Gripper SG90 | `~44 cm` | `~25 cm` | **Yes — 1× `30 cm` 22 AWG** (`55 cm` total) |

---

### Step 2 — Turntable

> **Check first:** Confirm `base_lid` is already sitting on `base` (it will not fit over `turntable` once mounted).

1. Test-fit `turntable` onto `base`'s flat glide ring with a round disc horn in the underside pocket. Stack printed `horn_shims` inside the pocket until `turntable` rests solidly on the glide ring without hanging on the servo spline.
2. Fasten the round disc horn into `turntable`'s underside pocket with **`4× M2 × 6`** (`3.8 mm` ceiling above the pocket keeps screw tips flush below the top surface).
3. Lower `turntable` onto the centered base spline so the left shoulder tower is on the left (`−y`) when facing forward (`+x`).
4. Tighten the **MG996R center horn screw** down through `turntable`'s center hole.

---

### Step 3 — Shoulder Servo & Upper Arm Left Cheek

![Shoulder close-up](renders/view_08_shoulder.png)

1. Mount the shoulder MG996R in `turntable`'s left tower **from the outside** (servo body and ears on the outside between the two triangular fins, **metal output shaft poking INWARD at the TOP** — ignore which end the wire exits). Fasten from the outside with **`4× M3 × 8`** (or stock ear screws).
2. Fasten a round disc horn into `upper_arm_left`'s pocket (flat side in pocket, raised hub sticking OUT) with **`4× M2 × 6`**. *(Optional)* Cover the `~1 mm` screw tips on the inner face with a small piece of electrical tape.
3. Press `upper_arm_left` straight **vertical (`90°`, closest spline tooth)** onto the centered (`1500 µs`) shoulder spline and tighten the **blunt-tip center horn screw** through the center hole. *(Keep **`upper_arm_right`** and **`idler_tower`** OFF until this screw is tight so your screwdriver has straight, unobstructed access.)*

---

### Step 4 — Elbow Servo & `forearm_left` (Before Closing the Upper Arm!)

![Back view showing idler tower and recessed bridge screws](renders/view_03_back.png)

1. Mount the elbow MG996R into `upper_arm_left`'s top cutout **from the outside** (same orientation as the shoulder servo: servo body and ears outside, **metal output shaft poking INWARD at the TOP tip**). Fasten from the outside with **`4× M3 × 8`**.
2. Fasten a round disc horn into `forearm_left`'s pocket (flat side in pocket, raised hub sticking OUT) with **`4× M2 × 6`** *(optional tape over the `~1 mm` inner tips)*.
3. *(Do this BEFORE bolting `upper_arm_right` on for wide-open screwdriver access!)* With the upper arm straight vertical, press `forearm_left` onto the centered (`1500 µs`) elbow spline at **`−90°`** (horizontal **forward**, pointing away from `turntable`'s rectangular wire slot, closest tooth) and tighten the **blunt-tip center horn screw**.

---

### Step 5 — Upper Arm Right Cheek, `idler_tower`, Forearm Right Cheek & `palm`

![Side profile showing shoulder 90 / elbow -90 alignment](renders/view_02_side.png)

1. Bolt both `bridge_upper` blocks between `upper_arm_left` and `upper_arm_right` (recessed counterbores on `upper_arm_right` face **outward**) using **`M3 × 10`** (or **`M3 × 8`** on the counterbored right side, `M3 × 10` / `M3 × 12` on the left side — `M3 × 12` bottoms out in the recessed counterbore holes).
2. Fit `idler_tower` over `upper_arm_right`'s shoulder pivot (built-in `1 mm` integral boss faces inward toward `upper_arm_right`).
3. Drive **`1× M3 × 12`** from outside `idler_tower` into `upper_arm_right` as the shoulder idler pivot.
4. Slide `idler_tower` along its `±1.5 mm` base slots until snug with smooth, bind-free rotation, then lock it to `turntable` with **`3× M3 × 12`** (or `M3 × 10`).
5. Bolt `bridge_fore` (middle) and `palm` (tip, flat gear deck UP) between `forearm_left` and `forearm_right` (recessed counterbores and built-in `1 mm` elbow pivot boss on `forearm_right` face **outward**) using **`M3 × 10`** (or **`M3 × 8`** on the counterbored right side).
6. Drive **`1× M3 × 12`** from outside `upper_arm_right` through `forearm_right`'s built-in `1 mm` pivot boss as the elbow idler pivot.
7. Route the shoulder, elbow, and gripper cables neatly down through `turntable`'s `14 × 22 mm` pass-through slot and out `base`'s rear `18 mm` (`−x`) cable chute (then tighten `base_lid`'s `6× M3 × 8` screws if you left them loose).

---

### Step 6 — Gripper

![Gripper assembly close-up](renders/view_07_gripper.png)

1. Insert the SG90 micro servo from below `palm` (ears flat on underside, shaft poking UP near the front tip) and fasten with its **2× SG90 ear screws**.
2. Poke out the `0.2 mm` sacrificial bridge in `gear_servo`'s center hole, seat the **single-arm SG90 horn** into the underside slot (arm pointing **along the finger**; trim tip if longer than `16.5 mm`), press both onto the centered (`1500 µs`) SG90 spline with the finger closed (`0°`), and secure with the SG90 horn screw *(use a spare `M2 × 6` if the included `M2 × 4` screw is too short)*.
3. Set `idler_post` on top of `palm`'s adjustment slot and thread **`1× M3 × 12`** loosely up from underneath `palm`.
4. Slide `gear_idler` onto `idler_post` so the two finger tips meet cleanly when closed.
5. Slip a strip of standard printer paper between the meshing gear teeth to set backlash, slide `idler_post` snug against the paper, tighten the bottom `M3 × 12`, and pull the paper out.
6. Retain `gear_idler` on top with `idler_cap` and **`1× M3 × 8`**.
7. *(Optional)* Wrap thin rubber strips or electrical tape on the inner fingertip faces for grip.

---

## 6. Calibration & First Test

1. Reconnect the 5 V barrel power and open `http://<board-ip>/`.
2. **Exit bench mode:** send `/cmd?c=B,0` (or reload the UI).
3. **Verify directions & center offsets:** gently jog each joint a few degrees from the sliders. If a joint moves the wrong direction or sits off-center, adjust its calibration via:
   - `/cmd?c=C,<joint>,<center_us>,<us_per_deg>,<dir>` (e.g. `C,0,1500,11.11,1`)
4. **Calibrate pot-wiper ADC feedback (if modded):** read the live raw millivolts at two known angles in `/state`, then set:
   - `/cmd?c=A,<joint>,<center_mv>,<mv_per_deg>`
5. Test **Park (`K`)**, **Home (`H`)**, and a gentle XYZ inverse-kinematics move (e.g. `P,150,0,50,15`). Keep the barrel plug within reach for instant power cut during initial tests.
