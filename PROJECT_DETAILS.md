# Comprehensive Technical Specification: LibBot Autonomous Library Station

## 1. Project Vision
LibBot is a high-fidelity robotic simulation designed to automate a library's "Fetch and Return" cycle. It integrates a modified KUKA YouBot with a custom 4-DOF arm, a FastAPI backend, an LLM-based natural language interface, and a real-time telemetry dashboard.

---

## 2. The Simulation Environment (CoppeliaSim)

### A. Robot Physical Configuration
- **Base:** 30x30 cm footprint.
- **Drive System:** 4x Mecanum wheels (scaled to 80mm diameter).
    - **Physics:** Uses actual roller physics from the KUKA YouBot model.
    - **Stability:** `BODY_MASS = 15.0 kg` (Optimized to prevent tipping during maximum arm extension).
- **The Arm (4-DOF):**
    - **Joints:** Yaw $ightarrow$ Shoulder Pitch $ightarrow$ Elbow Pitch $ightarrow$ Wrist Pitch.
    - **Dimensions:** $L_1 = 20\text{cm}$, $L_2 = 18\text{cm}$, $L_3 = 12\text{cm}$ (to gripper tip).
    - **Gripper:** Parallel dynamic fingers. Uses `rigid` mode (Clamp + Weld) for reliable book handling.
- **Vision:** `gripper_cam` mounted on the palm, providing 320x240 live feedback.

### B. Scene Surroundings
- **Cupboard_1:** The "Source" shelf where books are initially stored.
- **Cupboard_2:** The "Return" shelf where books are stored after being returned.
- **Drop_Table:** The interface point. The robot delivers books here for users and picks them up from here for return.
- **Obstacles:** Defined `WALLS` in `config.py`. The robot uses a waypoint system (`C.HUB`) to navigate around these walls without collisions.

---

## 3. Deep-Dive: Core Logic & Code Implementation

### A. Kinematics & Motion (`kinematics.py`)
The robot uses closed-form kinematics for deterministic, fast movement.

**1. Arm Inverse Kinematics (IK):**
Translates a target 3D point $(x, y, z)$ and a gripper pitch $\phi$ into joint angles.
- **Yaw:** $\text{atan2}(y, x)$
- **Pitch Logic:** Solves the 2D planar reach using the Law of Cosines to find the elbow angle $	heta_2$ and shoulder angle $	heta_1$.
- **Constraint:** If the point is beyond $L_1 + L_2$ or within the "dead zone" near the base, it returns `None`.

**2. Mecanum Drive Logic:**
Converts desired body velocity $(v_x, v_y, \omega_z)$ to individual wheel speeds:
- $\text{FL} = (v_x - v_y - k \omega_z) / R$
- $\text{FR} = (v_x + v_y + k \omega_z) / R$
- $\text{RL} = (v_x + v_y - k \omega_z) / R$
- $\text{RR} = (v_x - v_y + k \omega_z) / R$
*(Where $k = \text{wheelbase} + \text{track}$ and $R = \text{wheel radius}$)*

### B. The Orchestrator (`main_system.py` & `robot_controller.py`)
- **`YouBot` Class:** Wraps the ZMQ Remote API. It handles "S-curve" ramping for base acceleration to avoid physics glitches in CoppeliaSim.
- **Mission Execution:** 
    - **Fetch:** `go_to_book()` $ightarrow$ `pick_book()` $ightarrow$ `go_to_table()` $ightarrow$ `place_on_table()`.
    - **Return:** `go_to_table()` $ightarrow$ `pick_book()` $ightarrow$ `go_to_return_shelf()` $ightarrow$ `shelve_book()`.

### C. Intelligence & Backend (`llm_agent.py`, `app.py`, `db.py`)
- **LLM Integration:** Uses **Llama 3.2 (Ollama)**. The agent receives the current book catalog and user text, then outputs a structured plan (e.g., `kind: fetch, code: 'CS'`).
- **Data Layer:** SQLite database tracking:
    - `books`: Code, Title, Shelf, Status (`available`, `issued`, `in_transit`).
    - `missions`: Queue for the robot worker (`pending` $ightarrow$ `running` $ightarrow$ `done/failed`).
    - `members`: User IDs and loan limits.

---

## 4. Full Book Catalog & Mapping

| Code | Title | Default Shelf |
| :--- | :--- | :--- |
| **AC** | Analog Circuits | Cupboard_1 |
| **EDC** | Electronic Devices and Circuits | Cupboard_1 |
| **NT** | Network Theory | Cupboard_1 |
| **ADC** | Analog and Digital Communication | Cupboard_1 |
| **FOC** | Fiber Optic Communications | Cupboard_2 |
| **RASC** | Radar and Satellite Communications | Cupboard_2 |
| **ES** | Embedded Systems | Cupboard_2 |
| **CS** | Control Systems | Cupboard_2 |
| **IOT** | Internet of Things | Cupboard_2 |
| **CN** | Computer Networks | Cupboard_2 |

---

## 5. Project Status & Integration Guide for Agents

### Current State
- **Stability:** FIXED (15kg base mass).
- **Workflow:** FULLY IMPLEMENTED (Fetch from C1 $ightarrow$ Table $ightarrow$ Return to C2).
- **UI:** FUNCTIONAL (Real-time telemetry updates via `/api/robot/state`).

### How to Extend/Modify
1. **Physical/Environment Change:** 
   - Edit `config.py` $ightarrow$ Run `python sim_setup/build_scene.py` $ightarrow$ Save Scene.
2. **Adding New Logic:**
   - **New Move:** Add a method to `LibBot` in `robot_controller.py`.
   - **New Command:** Update the prompt logic in `llm_agent.py`.
   - **New Data:** Add fields to `SCHEMA` in `db.py`.
3. **Calibration:**
   - If the robot moves in the wrong direction, run `python main_system.py --calibrate --no-auth` to auto-fix `DRIVE_SIGNS`.
