# 🦾 Vision-Based Pick & Place Sorting — WLKATA Mirobot + OAK-D Lite

**QR Code & Colour Detection with 6-DOF Robotic Arm**  
EE5109 Control, Locomotion and Navigation | University of Galway | March 2026  
Group: Prasiddh Patel, Justin Varghese Issac, Yuqi Ma | Supervisor: Dr. Brian Deegan

---

## Overview

A vision-guided pick-and-place system integrating a WLKATA Mirobot 6-DOF desktop robotic arm with an OAK-D Lite RGB-D camera. The system detects objects at an inspection station and sorts them into designated bins using two perception modes:

- **Part I — QR Code Sorting:** reads QR labels ("engine" / "gearbox") and routes objects to the correct bin
- **Part II — Colour Sorting:** detects object colour (Red / Green / Blue) via HSV segmentation and places each object in its matching zone

A pneumatic suction cup end-effector handles all pick-and-place operations. All arm motion uses joint-space control for reliability.

> 🎬 **Demo video:** https://youtu.be/5BIL2J_hPSc?is=rBXbLqDmAbyrnpfc

---

## Hardware

| Component | Details |
|-----------|---------|
| Robot arm | WLKATA Mirobot 6-DOF (6R serial manipulator, ±0.2mm repeatability) |
| Camera | OAK-D Lite (Sony IMX214 4K RGB + stereo depth, Luxonis RVC2 SoC) |
| End-effector | Single-head pneumatic suction cup |
| Interface | USB virtual COM port (CH340 driver) → Windows laptop |
| Camera API | DepthAI v3 |

---

## System Architecture

```
OAK-D Lite Camera (640×480 BGR, DepthAI v3)
         │
         ├──► QR Detection    (pyzbar / ZBar)  ──► "engine" / "gearbox"
         └──► Colour Detection (OpenCV HSV)    ──► "red" / "green" / "blue"
                                                        │
                                              WlkataRobotController
                                              (wlkatapython UART)
                                                        │
                                            Joint-space waypoints
                                            pick_from_inspection()
                                            place_at(hover, pick)
```

---

## Results

![Arm performing colour sorting](media/arm_colour_sorting.png)

*WLKATA Mirobot sorting coloured blocks — blue, green, and red cubes visible*

![OAK-D Lite scanning QR code](media/arm_qr_camera.png)

*OAK-D Lite camera on tripod scanning a printed QR code in the inspection area*

![Terminal output](media/terminal_output.png)

*Part I complete — engine QR detected, arm executed pick-and-place successfully*

---

## Repository Structure

```
wlkata-sorting/
├── README.md
├── .gitignore
├── requirements.txt
│
├── src/
│   ├── lab_solution.py        # Main pipeline — QR + colour sorting (Part I & II)
│   ├── wlkata_controller.py   # Robot controller class — serial comms + motion primitives
│   └── generate_qr.py         # Offline tool — generates engine.png + gearbox.png QR codes
│
├── media/
│   ├── arm_colour_sorting.png
│   ├── arm_qr_camera.png
│   └── terminal_output.png
│
└── reports/
    ├── Lab_4_Report_EE5109.pdf
    └── 6DOF_Arm_Control_and_Manipulation_Report.pdf
```

---

## Setup

### Prerequisites

```bash
conda create -n ee5109 python=3.10
conda activate ee5109
pip install -r requirements.txt
```

### Hardware

1. Connect WLKATA Mirobot via USB — note the COM port (default `COM7`)
2. Mount OAK-D Lite on tripod overlooking the inspection area
3. **Close WLKATA Studio completely** before running any Python script — it holds the COM port exclusively

### Generate QR Codes (Part I only)

```bash
python src/generate_qr.py
# Produces engine.png and gearbox.png — print and attach to objects
```

---

## Usage

```bash
conda activate ee5109

# Part I — QR sorting only
python src/lab_solution.py --mode qr --objects 4

# Part II — Colour sorting only
python src/lab_solution.py --mode colour --objects 3

# Both parts sequentially
python src/lab_solution.py --mode both --objects 4

# Change COM port if needed
python src/lab_solution.py --mode qr --port COM5
```

**Live mode keys:** `q` quit &nbsp;|&nbsp; `r` reset vote buffer

---

## Calibrated Joint Positions

All positions are `[J1, J2, J3, J4, J5, J6]` in degrees. Hover = pick with J2 raised 20° for safe lift.

| Position | J1 | J2 | J3 | J4 | J5 | J6 |
|----------|----|----|----|----|----|----|
| Inspection pick | -7 | 28 | 37 | 0 | -63 | 0 |
| Inspection hover | -7 | 8 | 37 | 0 | -63 | 0 |
| Engine pick | -63 | 42 | 14 | 0 | -63 | 0 |
| Engine hover | -63 | 22 | 14 | 0 | -63 | 0 |
| Gearbox pick | -49 | 51 | 0 | 0 | -55 | 0 |
| Gearbox hover | -49 | 31 | 0 | 0 | -55 | 0 |
| Red pick | 35 | 57 | -10 | 5 | -40 | 15 |
| Green pick | 49 | 40 | 18 | 12 | -47 | 15 |
| Blue pick | 77 | 29 | 36 | 0 | -63 | 5 |

---

## Colour HSV Thresholds

| Colour | H Low | H High | S Low | Notes |
|--------|-------|--------|-------|-------|
| Red | 0–10 + 170–180 | — | 120 | Dual-range (HSV hue wraps at 180) |
| Green | 56 | 80 | 60 | Tuned via live HSV calibration script |
| Blue | 100 | 130 | 120 | Standard blue range |

---

## Key Engineering Challenges Solved

**DepthAI v3 API breaking changes** — `dai.node.ColorCamera`, `getOutputQueue()` removed in v3. Migrated to new pipeline-based API with `Camera` node and `createOutputQueue()`.

**Arm "Hold/Alarm" state on startup** — wlkatapython's `getStatus()` crashes on state check. Fixed with a custom unlock sequence: soft reset (`%`) → wait 4s → `$X` → `$21=0` (disable hard limits) → `$X` → then `mirobot.init()`.

**Hard limit errors during homing (A101)** — arm physically near limit switches. Fixed by disabling hard limits with `$21=0` before homing and repositioning arm to neutral upright pose before powering on.

**`wlkata_controller.py` mixed tabs/spaces** — original repo file caused `IndentationError` on line 111. Fully rewritten with consistent 4-space indentation.

**`generate_qr.py` bug** — both QR codes were being saved to `gearbox.png` (wrong filename for engine). Fixed filename, updated matching to use `"engine" in qr_data` instead of exact `==`.

**Green colour not detected** — default HSV range missed the specific green shade. Tuned via live HSV click tool: correct range H=56–80.

**XYZ coordinate control unreliable** — `writecoordinate()` caused timeouts. Switched entirely to `writeangle()` (joint-space control) which proved reliable throughout.

---

## Module Responsibilities

**`wlkata_controller.py`** — low-level serial communication only. Handles connect/disconnect, soft reset + unlock sequence, homing, `set_joint_angles()`, `set_pump()`. Hides all GCode details from higher-level code.

**`lab_solution.py`** — task-level logic. Initialises camera and robot, runs QR/colour detection, maps detections to destinations, calls `pick_from_inspection()` and `place_at()` motion primitives.

**`generate_qr.py`** — offline helper. Generates printable QR code images for engine and gearbox labels.

---

## Contact

**Justin Issac** — MSc Intelligent Robotics, University of Galway  
[GitHub](https://github.com/JustinIssac)
