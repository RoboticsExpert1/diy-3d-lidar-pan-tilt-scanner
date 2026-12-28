# Pan-Tilt LiDAR 3D Mapper (28BYJ-48 ×2 + VL53L0X)

[English](README.md) | [한국어](README.ko.md)

[![Watch the build video](https://img.youtube.com/vi/_S7-_IcRZ8g/maxresdefault.jpg)](https://youtu.be/_S7-_IcRZ8g)

[![Operation example](docs/operation.gif)](https://youtu.be/_S7-_IcRZ8g)

A 3D scanner that copies a real room into a point cloud and a mesh with **one distance sensor and two cheap stepper motors**. About 10,000 KRW (~US$8) of parts, 3D-printed.

| | |
|---|---|
| Video | https://youtu.be/_S7-_IcRZ8g |

> **Subtitles in 21 languages.** Turn on CC in the video and pick your language: Korean, Dutch, German, Russian, Vietnamese, Bengali, Spanish, Arabic, English, Ukrainian, Italian, Indonesian, Japanese, Chinese (Traditional), Thai, Turkish, Portuguese, Polish, French, Filipino, Hindi.

## What's in this repo

| Path | Contents |
|---|---|
| [3D Model/pan_tilt_lidar_assembly.step](3D%20Model/pan_tilt_lidar_assembly.step) | STEP file of the whole assembly (mm) |
| [English/](English) | **English version** of the code: comments and GUI text in English (everything below is inside it) |
| [한국어/](한국어) | Korean version of the same code |
| [English/controller/](English/controller) | Python controller (`app.py`) |
| [English/urdf/](English/urdf) | URDF and link meshes (used by the controller for the 3D model and dimensions) |
| [English/firmware/lidar_scanner/](English/firmware/lidar_scanner) | Arduino firmware |
| [docs/](docs) | Images used in this README |

The two code versions behave the same. Only comments, GUI labels, and messages differ.
The STEP file is built from the part meshes, so its curved surfaces are faceted and it is meant for viewing and checking fit, not for editing.

## How it works

The pan and tilt axes meet at one point **O** (82 mm above the base bottom). The tilt axis is driven directly by its motor.
The sensor, a SeenGreat **SG-S53-L0X** (25×18 mm, VL53L0X chip on the back), sits **17.6 mm along the optical axis and 41 mm up** from O.
The Arduino and the ULN2003 drivers stay outside the device.

| Dimension | Value |
|---|---|
| Mounting flange | Ø89, 4 × M4 through holes (radius 39.5, at 45°) |
| Base / turntable | Ø67 × 36 / Ø72 |
| Overall height | about 142 mm |

### Kinematics

```
P = O + Rz(pan) · [ (0.0176 + r) · f + 0.041 · u ]
f = (cos t, 0, sin t)      optical axis,  t = tilt (+ is up)
u = (-sin t, 0, cos t)     perpendicular to the axis, pointing up
r = measured distance [m]
```

Expanded: with `d = 0.0176 + r` and `L = d·cos t − 0.041·sin t`, `x = L·cos p`, `y = L·sin p`, `z = 0.082 + d·sin t + 0.041·cos t`.
The dimensions are read from `English/urdf/pan_tilt_lidar.urdf`. Run `python English/controller/test_kinematics.py` to check that the controller's formula matches the URDF forward kinematics.

## Purchased parts

- 28BYJ-48 (5 V) + ULN2003 ×2, Arduino Uno, SeenGreat SG-S53-L0X
- **M4×6 socket head screws (head Ø7)** ×10: pan motor 2, tilt motor 2, upright feet 4, tilt pivot 1, bottom cap 1
- M4 flat washer (Ø9) ×1 (tilt pivot), 688 bearings ×2, M2 tapping screws ×2 (sensor)
- 4 sets of M4 bolts and nuts for mounting (length = mounting surface thickness + 8 mm), 5 V 2 A adapter

All screw holes are Ø3.65 direct-tap holes.

## Wiring

| Connection | Pins |
|---|---|
| Pan ULN2003 IN1..IN4 | D8, D9, D10, D11 |
| Tilt ULN2003 IN1..IN4 | D4, D5, D6, D7 |
| VL53L0X SDA / SCL | A4 / A5 |
| VL53L0X VIN / GND | 5V / GND |
| ULN2003 + / − | External 5 V 2 A. Share GND with the Uno |

The motor cables (about 25 cm) and the sensor cable leave the base and run to the external Uno and ULN2003, so **you need extension wires**. The pan range is ±155°.

## Firmware

Arduino IDE → Library Manager → install **"VL53L0X" by Pololu** → upload `English/firmware/lidar_scanner/lidar_scanner.ino` (or the same file in `한국어/`) (board: Arduino Uno).

- Both motors run half-step at the same time from a 10 kHz Timer1.
- **Acceleration and deceleration happen only in the margin outside the scan range.** Only samples taken while both axes were at constant speed are sent as `S`. The rest are sent as `R` and are used only to draw the beam.
- The pan scan range is ±150°; the real travel limit is ±155° (the cable slot bridge).
- The pan axis keeps sweeping left and right, and the tilt axis keeps rising at a very slow constant speed. Neither motor stops.
- Each point's angle is the midpoint of the start and end positions of its measurement.

## Controller

```
cd English                (or  cd 한국어  for the Korean GUI)
pip install -r requirements.txt
run_controller.bat        (or  python controller/app.py)
run_simulation.bat        (virtual room scan, no hardware needed)
```

- **Top left**: the URDF model follows the real motor positions, and a red line shows the laser beam.
- **Bottom left**
  - Port / connect, start / stop
  - **Speed** (constant pan speed, 2 to 45 °/s)
  - **Resolution**: the range is computed from `speed × laser measurement period (20 to 200 ms)`. The sensor timing budget follows the resolution you pick.
  - Scan range, set origin
- **Right**: while scanning, the STL surface (colored by height) and the points are drawn live. **[Save STL]** writes a binary STL in mm, and **[Save point cloud (XYZ)]** writes a text file.
  - The STL surface uses a 1° angle grid (or the chosen resolution if it is coarser). Each grid vertex takes the median distance of its 3×3 neighborhood. The raw measurements stay in the XYZ point cloud.

### Controller screen guide

Every control in the screenshot is numbered in the order you use it. (The screenshot was taken in simulation mode, so it needs no hardware.)

![Controller guide](docs/en_usage.png)

| # | Control | What to do |
|---|---|---|
| 1 | **Port** | Pick the Arduino's COM port and connect. Choose *Simulation* to try the program without hardware. |
| 2 | **Zero alignment: jog buttons** | Move the pan (left/right) and tilt (up/down) axes by 5° or 1° steps. |
| 3 | **[Set zero] / [Go home]** | Store the current pose as 0° / return to it. See the next section. |
| 4 | **Speed** | Constant pan speed while scanning (2 to 45 °/s). |
| 5 | **Resolution** | Point spacing. The possible range is `speed × measurement period`, and the estimated scan time is shown next to it. |
| 6 | **Pan range / Tilt range** | The part of the room to scan. Pan is limited to ±150°. |
| 7 | **One-way scan** | Measures only while the pan axis moves in one direction and returns fast. It is slower, but it avoids the backlash offset between passes. Leave it off to measure on both passes. |
| 8 | **2D mode** | Fixes the tilt at the *2D height* and keeps sweeping left and right until [Stop]. Use it as a 2D LiDAR. |
| 9 | **[Start] / [Stop]** | Start or end the scan. |
| 10 | **[Save STL] / [Save point cloud (XYZ)]** | Write the result when the scan is done. STL is binary in mm, XYZ is a text file. |

### Motor zero alignment (do this first)

The 28BYJ-48 has **no home sensor**, so the program cannot know where the motor is pointing when it powers on. It only counts steps from wherever it started. If the zero is wrong, **every measured angle is off by the same amount**, and a flat wall comes out tilted or bent.

![Zero alignment before and after](docs/en_zero.png)

1. Power on and connect (or pick *Simulation*).
2. Use the **jog buttons** (5° = coarse, 1° = fine) until the sensor looks **straight ahead and exactly level**. Aim at a wall or a laser level line if you have one.
   - Left picture: the head is 15° to the right and 10° up, and the status bar shows `pan 15.02° tilt 9.98°`.
   - If a button moves the wrong way, tick **Invert pan** or **Invert tilt**.
3. Press **[Set zero]**. The status bar changes to `pan 0.00° tilt 0.00°` (right picture). From now on 0° means straight ahead.
4. **[Go home]** drives both axes back to this zero. Use it to check that the head returns to the same pose.
5. Redo this after you move the motors by hand or power-cycle the board.

> Why it matters: the position of every point is computed from the pan angle, the tilt angle and the distance. A 2° zero error shifts a point at 2 m by about 7 cm, and a floor scan will not look flat.

### Scanning step by step

1. Place the scanner on a flat surface, with about 20 cm of free space around it and the target 0.2 to 2 m away.
2. Align the zero (section above).
3. Choose a speed and a resolution. For a first test use speed 45 °/s and resolution 3° (about 7 minutes for the ranges in the screenshot). For a detailed scan use 20 °/s and 1° (about 25 minutes for pan ±90°, tilt −60° to 45°).
4. Set the pan and tilt ranges, and tick **One-way scan** for the cleanest result.
5. Press **[Start]**. The STL surface and the points are drawn live on the right.

![Scan result](docs/en_scan_plain.png)

6. When it says *Scan complete*, press **[Save STL]** and **[Save point cloud (XYZ)]**. Open the STL in any viewer or slicer, or the XYZ in CloudCompare or MeshLab.
7. Press **[Clear map]** before the next scan.

## Limits

- The VL53L0X beam spreads about 25°, so corners come out rounded. The effective range is about 2 m in long-range mode.
- The 28BYJ-48 has about 1° of gear backlash. Scan lines of a back-and-forth sweep can be slightly offset from each other.

## License

[LSC Personal Use License v1.2](LICENSE.en.md) (Korean original: [LICENSE](LICENSE)). Free for personal, non-commercial use. You may freely publish videos, photos and posts of what you built if you link to the original YouTube video or channel and, if you changed anything, say what differs from the original (section 3-1). Commercial use, company or institutional use, and redistributing the files need prior written permission.

## Author

LEE SUCHEOL (이수철) · YouTube [Roboticist Lee Sucheol (@robotics_expert)](https://www.youtube.com/@robotics_expert) · GitHub [RoboticsExpert1](https://github.com/RoboticsExpert1)
