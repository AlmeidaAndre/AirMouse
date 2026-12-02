# AirMouse clip-on pod

A two-part printed pod that clips onto the bottom of a **Redmi Buds 6 Play**
charging case. The case stays untouched and keeps working. The electronics sit
in the pod.

- `airmouse_pod.scad`: parametric model (OpenSCAD)
- `pod_base.stl`: electronics tub
- `pod_top.stl`: plate + fitted cup that the earbud case presses into
- `preview_assembled.png`, `preview_layout.png`: renders

## Measure first

The defaults use the official case size (53.9 × 53.9 × 27.4 mm). The corner
radius (`case_r_xy = 14`) and bottom edge rounding (`case_r_bot = 6`) are
**guesses**. Measure your case and edit the top of the `.scad` file, then re-export:

```sh
openscad -D 'part="base"' -o pod_base.stl airmouse_pod.scad
openscad -D 'part="top"'  -o pod_top.stl  airmouse_pod.scad
```

Tip: print `part="top"` with `plate_t = 0.6` and `cup_h = 3` first. That's a
quick test ring to check the fit before printing the real parts.
If the case's own USB-C port is covered by the cup wall, set `case_port_notch = true`
and choose `case_port_side`.

## Parts

| Part | Notes |
|---|---|
| ESP32-C3 Super Mini | Its USB-C port is the pod's only port, for both charging and flashing |
| TP4056 module **with protection** (DW01 + 8205A, 6 pads) | Desolder its USB port; it's charged from the Super Mini's 5V pin |
| Schottky diode (1N5817, SS14, BAT54…) | Power path, see below |
| GY-521 (MPU-6050) | Header pins removed |
| LiPo 402030 (~200 mAh, 30 × 20 × 4 mm) | Taped on top of the TP4056 |
| SS12D00 slide switch | Power switch, right side wall |
| 3× M2 × 8 countersunk self-tapping screws | Go through the top plate into the base bosses |

## Wiring

```
Super Mini 5V ──────────────────────────────┬──> TP4056 IN+
                                            │
TP4056 OUT+ ──> switch ──> diode ──|>|──────┘  (cathode/band toward 5V)
Super Mini GND ──> TP4056 IN-, TP4056 OUT-
LiPo + / -     ──> TP4056 B+ / B-

Super Mini 3V3 -> GY-521 VCC       GND   -> GY-521 GND
Super Mini GPIO4 -> SDA            GPIO5 -> SCL
```

- **USB plugged in:** USB 5V powers the board and charges the battery through
  the TP4056. The diode stops USB power from reaching the battery directly,
  which would bypass the charger. **Never leave the diode out.**
- **Unplugged:** the battery powers the board through the switch and the diode.
- The battery charges even with the switch OFF.
- The diode drops ~0.3 V, so the board runs until the battery reaches ~3.6 V.
  That's most of the battery's capacity.

### ⚠ Set the charge current

TP4056 modules ship set to **1 A**, far too much for a 200 mAh cell, and more
than you want through the Super Mini's USB trace. Replace the module's
R_PROG resistor (usually marked `122`, 1.2 kΩ) with **10 kΩ (~130 mA)**.
6.8 kΩ (~180 mA) is also fine.

Firmware pins: SDA = GPIO 4, SCL = GPIO 5 (set in `airmouse_config.h`).

## Layout (top view, USB facing you)

```
          back
  +-------------------------+
  |   [battery on TP4056]   |
  |[GY-521]              o  |
  |                     [sw]  <- switch lever, right wall
  |  o     [Super Mini]  o  |
  +--------[USB-C]----------+
          front (you)
```

`preview_layout.png` shows the same layout in 3D. To check your own changes for
collisions, render `-D 'part="layout"'`.

## Assembly notes

- **Antenna:** the Super Mini's antenna is its back end, the end opposite the
  USB port. Keep wires and the battery away from it. The layout leaves about 12 mm.
- **IMU:** glue or tape the GY-521 flat and firmly in its pocket. Any rattle
  will be detected as taps.
- **Super Mini:** it sits on two rails so wires soldered underneath have room.
  Push it against the front wall and hot-glue it.
- **Attaching the case:** it's a friction fit. If it's loose, add a thin piece of
  silicone "nano" tape to the cup floor. Tune `fit` if it's too tight.
- **Printing:** PETG or PLA, 0.2 mm layers, no supports. Print the base floor-down
  and the top plate-down.

## Firmware axis settings

Hold the pod flat in your palm, case lid up, USB toward you. The yaw axis is the
sensor's Z axis (`YAW_AXIS 2`). The pitch axis is whichever GY-521 silkscreen
arrow points **left/right** in the pod (X → `PITCH_AXIS 0`, Y → `PITCH_AXIS 1`).
Flip `X_SIGN` / `Y_SIGN` if the cursor moves backwards. The settings are in
`components/airmouse_core/include/airmouse_config.h`.
