# DUM-E Autonomous Library Mobile Manipulator: Complete Architecture & Handoff Guide (For Antigravity / Coding Agents)

This document explains the **DUM-E Mark 2 (Z-Lift)** project from scratch: mechanical design, CAD-to-CoppeliaSim pipeline, software architecture, hardware pinout, critical geometry invariants (do not break), and exact run/verification commands.

---

## 1. Project Goal & Hard Engineering Constraints
DUM-E is an autonomous library mobile manipulator that fetches and returns engineering textbooks (up to **1.0 kg**) between two 2-rack wooden cupboards (`Cupboard_1`, `Cupboard_2`) and an operator kiosk desk (`Drop_Table`), then parks inside its standby charging bay (`Home_Dock`).

| Parameter | Verified Value |
| :--- | :--- |
| **Compute & Control** | Arduino UNO Q 2GB (`ABX00162`: QRB2210 Linux MPU + STM32U585 3.3V MCU) |
| **Payload Rating** | Up to **1.0 kg** textbook (`BOOK_SIZE = 0.15 × 0.04 × 0.21 m`) |
| **Total Loaded Mass** | **5.45 kg** (`4.45 kg` dry + `1.0 kg` book) |
| **Chassis Footprint** | `350 × 300 × 8 mm` deck (`DECK_Z = 64.0 mm`, top at `68.0 mm`) |
| **Drive Base** | 4x Johnson 12V 300RPM (`30 kg·cm`, `2.94 N·m`) + 4x 80 mm Mecanum wheels (`WHEEL_X = 0.145 m`, `WHEEL_Y = 0.182 m`) + 2x L298N + 3S 2200mAh 30C LiPo |
| **Speed & Stability** | `0.90 m/s` max linear speed, `1.80 m/s²` trapezoidal ramp, `9.43 cm` static anti-topple margin, braking Safety Factor `SF = 4.23` at `Z_LIFT_TRAVEL = 0.20 m` |
| **Z-Lift Mechanism** | NEMA 17 + 5x8 Coupler + 600 mm 4-start T8 Lead Screw (`8 mm/rev`) + 2x 600 mm Smooth Rods + 4x LM8UU + SK8 supports (`0.155 m -> 0.685 m`, `53.0 cm` stroke) |
| **Horizontal Puller & Gripper** | 2x MG996R servos (Direct PWM), `160 mm` puller stroke (`PULLER_STROKE = 0.160 m`) supported by twin `250 mm` linear guide rails, parallel gripper, and UVC 720p webcam (`gripper_cam`) |
| **Real Almari Dimensions** | Outer width `0.8382 m` (`2'9"`), Inner width `0.7874 m` (`2'7"`), Total height `0.9144 m` (`3'0"`), Kickplate `0.1651 m` (`6.5"`), Rack 1 opening `0.3048 m` (`1'`), Divider `0.1270 m` (`5"`), Rack 2 floor `0.5969 m` (`23.5"`), Top lip `0.0127 m` (`0.5"`) |
| **Standby Home Dock** | `Home_Dock` at `(-0.85, -0.82, 0.0)` with charging tower, cyan guide rails, and brass contacts |
| **Final Hardware BOM** | **₹15,448** (19 items, tracked in `DUM_E_1kg_Fast_Lift_BOM_FINAL.xlsx`) |

---

## 2. Repository Structure & File Responsibilities

```text
DUM-E/
├── config.py                         # Single source of truth: dimensions, physics, Almari specs, HOME_DOCK_POS, UNO Q pinout
├── kinematics.py                     # Mecanum inverse kinematics, Z-Lift FK/IK, trapezoidal velocity profiler
├── robot_controller.py               # CoppeliaSim ZMQ controller, mission polling loop, fetch/return/shelve/return_to_dock, camera stream
├── setup_zlift_scene.py              # Builds full CoppeliaSim scene: imports color-grouped robot STLs + Corridor, Almaris, Drop_Table, Home_Dock, 10 3D QR books
├── app.py                            # FastAPI + SQLite web kiosk backend & live MJPEG/status UI (http://127.0.0.1:8000)
├── db.py                             # SQLite schema, 10-book catalog, member auth, mission queue, duplicate return guard
├── hardware_bridge.py                # Serial/Unix-socket bridge to Arduino UNO Q 2GB STM32 MCU
├── sync_simulation.py                # Syncs DB state and book_home_matrices.json with CoppeliaSim
├── verify_physics.py                 # 6-point offline physics, kinematics, anti-topple, and pinout audit
├── verify_assembly_and_sim.py        # Offline CAD/clearance audit + live CoppeliaSim joint/camera/QR/Home_Dock self-test (--live)
├── book_home_matrices.json           # Saved exact 3D home pose matrices for all 10 books
├── ANTIGRAVITY_PROJECT_GUIDE.md      # This file
├── assets/qr/<CODE>.png              # 10 scannable Version-1 QR code PNGs (verified with OpenCV QRCodeDetector)
├── firmware/dume_unoq_zlift/
│   └── dume_unoq_zlift.ino           # Arduino UNO Q 2GB STM32 firmware (3.3V logic safe, 17 unique pins)
└── cad/
    ├── components/                   # 14 real uploaded GrabCAD .step/.stp/.stl component models
    ├── meshes/                       # Generated/exported binary STL meshes (meters) + coppelia_assembly_meta.json + 10 qr_<CODE>.stl
    ├── dume_zlift_assembly.py        # Parametric CadQuery assembly & color-grouped CoppeliaSim STL exporter (--export-coppelia-meshes)
    ├── generate_meshes.py            # Fallback procedural binary STL generator (45-deg Mecanum wheels, motors, webcam, etc.)
    └── generate_qr.py                # Pure-Python QR encoder generating both PNGs and 3D black QR STL meshes (qr_<CODE>.stl)
```

---

## 3. End-to-End Pipeline: How the System Works

### Step A: Real-STEP CAD Export (`cad/dume_zlift_assembly.py`)
1. Loads all 14 real component files from `cad/components/` (`uno_q_2gb.step`, `mecanum_wheel_lh.step`, `mecanum_wheel_rh.step`, `johnson_300rpm.step`, `nema17_42x48.step`, `xl4015_5a.step`, `l298n_controller.stl`, `coupler_5x8.step`, `t8_brass_nut.step`, `sk8_support.step`, `lm8uu_bearing.step`, `mg996r_servo.stp`, `robotic_gripper.step`, `uvc_webcam.step`).
2. Orients and scales each component into the robot coordinate frame (**+X = Forward toward books, +Y = Left, +Z = Up**).
3. Exports **15 color-grouped binary STL sub-assemblies** in meters into `cad/meshes/` (`Chassis_Deck`, `Motors_And_Mast`, `Chrome_Rods_And_Coupler`, `Wheel_Hub_Couplers`, `Arduino_UNO_Q`, `L298N_Drivers`, `XL4015_Bucks`, `LiPo_Battery`, `Z_Carriage_Assembly`, `MG996R_Puller`, `Puller_Tray_Assembly`, `Gripper_Assembly`, `UVC_Webcam`, `Wheel_LH`, `Wheel_RH`) and writes their exact centered world coordinates, sizes, bboxes, and RGB colors to `cad/meshes/coppelia_assembly_meta.json`.

### Step B: CoppeliaSim Scene Construction (`setup_zlift_scene.py`)
1. Connects to CoppeliaSim via ZMQ Remote API (`localhost:23000`).
2. Builds the static library environment directly in CoppeliaSim:
   - `Corridor_Track` (`4.4 × 2.4 × 0.004 m`, top at `+0.004 m` to prevent floor Z-fighting)
   - `Cupboard_1` (`X = 1.65..1.95, Y = +0.50`) and `Cupboard_2` (`X = 1.65..1.95, Y = -0.50`) with exact measured 2-rack Almari dimensions
   - `Drop_Table` (`X = -1.85, Y = 0.0`) with orange `Drop_Spot` and monitor
   - `Home_Dock` (`X = -0.85, Y = -0.82`) standby parking & charging bay
3. Imports the color-grouped CAD STLs into the articulated `LibBot` hierarchy (`rollingJoint_fl/fr/rl/rr`, `z_lift_joint`, `puller_slide_joint`, `finger_l/r`, `gripper_cam`) and spawns `LibBot` parked inside `Home_Dock`.
4. Spawns all 10 textbooks (`AC, EDC, NT, ADC, CS, FOC, RASC, ES, IOT, CN`), each with a white spine backing (`<CODE>_QR_Bg`) and a **3D black QR STL mesh (`cad/meshes/qr_<CODE>.stl`)** parented directly to the book's `-X` front spine.

### Step C: Autonomous Mission Flow (`app.py` -> `db.py` -> `robot_controller.py`)
1. Student/operator issues or returns a book via the FastAPI web kiosk (`http://127.0.0.1:8000`).
2. `db.py` queues a mission (`fetch` or `return`) in SQLite.
3. `robot_controller.py`'s background polling thread claims the mission and executes:
   - **Fetch (`fetch_book`)**: Drive from `Home_Dock` -> Cupboard slot -> Z-lift to Rack 1 (`0.270 m`) or Rack 2 (`0.685 m`) -> extend `puller_slide_joint` -> close gripper & attach book -> retract -> lower Z-lift to safe travel height (`0.200 m`) -> drive to `Drop_Table` -> place book on `Drop_Spot` -> **`return_to_dock()`** (retract slide, lower Z-lift to `0.200 m`, open gripper, drive back into `Home_Dock`).
   - **Return (`return_book`)**: Drive from `Home_Dock` -> `Drop_Table` -> pick book -> drive to book's exact home Almari slot (`HOME_BOOK_CENTERS_M`) -> shelve book -> **`return_to_dock()`**.

---

## 4. Critical Geometry & Simulation Invariants (DO NOT BREAK)
These were root-caused and fixed across multiple CoppeliaSim test iterations. Any future edit must preserve them:

1. **NEVER use `sim.createTexture()` for Book QR Codes**:
   - In CoppeliaSim ZMQ Remote API, `sim.createTexture()` spawns planes at `(0, 0, 0)` on the floor. Always use the pre-generated 3D STL meshes `cad/meshes/qr_<CODE>.stl` parented to each book's `-X` face.
2. **Center Exported STLs Before `exportStl()`**:
   - `_export_subassembly_m()` translates each compound by `(-cx, -cy, -cz)` before saving STL so `sim.setObjectPosition(h, -1, center_m)` has zero double-offset floating error.
3. **Johnson 300RPM Eccentric Shaft Coaxiality**:
   - `johnson_300rpm.step` has its 6 mm shaft along `+Z` with a **`9.54 mm` eccentric offset**. `load_johnson_motor()` applies `R_x(-90°)` + `R_y(180°)` + `translate(0, 0, -9.54)` so the 6 mm shaft points outward (`+Y` for left, `-Y` via `180°` Z-yaw for right) at exact `Z = 40.0 mm`, coaxial with the wheels and gold CNC couplers.
4. **Symmetric Wheel Hub Couplers (`extrude(..., both=True)`)**:
   - In CadQuery, `Workplane("XZ")` normal points along `-Y`. Always use `both=True` in `make_wheel_hub_coupler_y()` so Left (`+Y`) and Right (`-Y`) couplers are mirror-symmetric (`|Y_center| = 0.00 mm`).
5. **Mecanum Wheel 80 mm OD & 10.7+ mm Side Clearance**:
   - `load_wheel_upright()` scales GrabCAD wheel STLs to exact `80.0 mm` OD and mounts them at `WHEEL_Y = 0.182 m` (`config.py` + `dume_zlift_assembly.py`), clear of the `±0.150 m` chassis deck.
6. **NEMA 17 Upright Alignment**:
   - Raw `nema17_42x48.step` has its 5 mm shaft along `+Y`. `load_nema17_upright()` applies `R_x(+90°)` and `+9.5 mm` X-shift (compensating for the rear wire connector) so the 5 mm shaft points straight UP (`+Z`) at `(0, 0)` into `Coupler_5x8mm`.
7. **Gripper Orientation (`R_z(-90°)`)**:
   - Raw `robotic_gripper.step` has jaws along `+Y`. `load_gripper_oriented()` keeps it flat/upright and rotates **`-90°` about Z** so jaws point forward (`+X`) toward the books.
8. **Twin 250 mm Puller Guide Rails**:
   - `Puller_Tray_Assembly` includes twin `250 × 8 × 8 mm` guide rails (`y = ±26 mm`, `x = -115..+135 mm`) so at full `140 mm` pickup/drop extension, `35 mm` of rail stays locked inside `Z_Carriage` (never floating).
9. **Deck Non-Overlap Layout**:
   - `LiPo_Battery` (`36 × 105 × 26 mm` transverse at `x = -148 mm`) has `27.4 mm` clearance behind `Arduino_UNO_Q` (`x = -65 mm`), and `XL4015` bucks sit at `x = -135 mm, y = ±95 mm`.
10. **Vision Sensor Explicit Handling**:
    - `gripper_cam` is created with `options = 0` (auto-handled by CoppeliaSim). Always wrap `sim.handleVisionSensor(cam)` in `try/except: pass` before calling `sim.getVisionSensorImg(cam)`.

---

## 5. Arduino UNO Q 2GB Pinout (`ABX00162`, 3.3V Logic Safe)
All 17 pins are unique (`A0`/`A1` intentionally left free):
- **Z-Lift Stepper (A4988)**: `STEP = D2`, `DIR = D3`, `EN = D4` (Active LOW holding torque)
- **Front Mecanum L298N**: `ENA = D5 (~)`, `IN1 = D7`, `IN2 = D8`, `ENB = D6 (~)`, `IN3 = D11`, `IN4 = D12`
- **Rear Mecanum L298N**: `ENA = D9 (~)`, `IN1 = D13`, `IN2 = A2`, `ENB = D10 (~)`, `IN3 = A3`, `IN4 = A4`
- **Servos (Direct PWM)**: `SERVO_SLIDE (MG996R #1) = A5`, `SERVO_GRIP (MG996R #2) = D20`

---

## 6. How to Build, Verify, and Run

Open CoppeliaSim first (ZMQ Remote API runs on port `23000` by default), then run inside `DUM-E/`:

```bash
# 1. Export all 15 color-grouped robot CAD sub-assemblies from real STEP files (requires cadquery)
python cad/dume_zlift_assembly.py --export-coppelia-meshes

# 2. Build the CoppeliaSim scene (imports robot CAD + builds Almaris, Drop_Table, Home_Dock, 10 3D QR books)
python setup_zlift_scene.py

# 3. Run offline physics & live CoppeliaSim geometry/actuation/camera self-tests
python verify_physics.py
python verify_assembly_and_sim.py --live

# 4. Launch the autonomous web kiosk & mission worker (http://127.0.0.1:8000)
python app.py
```

*(If `cadquery` is not installed, skip step 1; `setup_zlift_scene.py` falls back seamlessly to the pre-generated `cad/meshes/*.stl` component meshes.)*
