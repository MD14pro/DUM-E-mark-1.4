"""
robot_controller.py
===================
DUM-E Autonomous Library Station Robot Controller (v3.0 — 1kg Fast Z-Lift).

Upgrades for Real-World 1.0 kg Payload + Fast Speed + Zero Topple:
------------------------------------------------------------------
1. Dual-Mode Mechanism Support (Z-Lift Primary + 4-DOF Fallback):
   - Primary ('zlift'): Vertical NEMA 17 + 600mm T8 Lead Screw (`z_lift_joint`,
     0.155m to 0.685m = 53cm stroke) + MG996R Horizontal Puller (`puller_slide_joint`)
     + Parallel Gripper (`finger_l`, `finger_r`).
   - Fallback ('4dof'): Automatically falls back to legacy 4-DOF joints if an
     older .ttt scene is loaded.
2. Zero-Topple Low-CG Travel & Trapezoidal Acceleration Limiting:
   - Always retracts slide and lowers Z-carriage to `Z_LIFT_TRAVEL` (0.20m)
     before driving, guaranteeing SF = 2.18 braking stability on 1.0 kg books.
   - `drive_to()` uses `K.trapezoidal_step` (`LIN_ACCEL = 1.80 m/s^2`,
     `MAX_LIN_SPEED = 0.90 m/s`) to eliminate sudden jerks and L298N spikes.
3. Arduino UNO Q 2GB Hardware Bridge:
   - Mirrors drive, Z-lift, puller, and gripper commands to STM32U585 over
     `/var/run/arduino-router.sock` when running on the UNO Q 2GB Linux MPU.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from typing import Callable, Optional

try:
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
except ImportError:
    RemoteAPIClient = None

import config as C
import db as db
import kinematics as K
from hardware_bridge import ArduinoUnoQBridge


BOOK_MATRICES_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'book_home_matrices.json')

HOME_BOOK_CENTERS_M: dict[str, list[float]] = {
    # Cupboard_1 (Real Almari: X=1.65..1.95, Y=+0.50, W=0.838m)
    'AC':   [1.740,  0.260, 0.270],
    'EDC':  [1.740,  0.500, 0.270],
    'NT':   [1.740,  0.740, 0.270],
    'ADC':  [1.740,  0.380, 0.702],
    'CS':   [1.740,  0.620, 0.702],
    # Cupboard_2 (Real Almari: X=1.65..1.95, Y=-0.50, W=0.838m)
    'FOC':  [1.740, -0.740, 0.270],
    'RASC': [1.740, -0.500, 0.270],
    'ES':   [1.740, -0.260, 0.270],
    'IOT':  [1.740, -0.620, 0.702],
    'CN':   [1.740, -0.380, 0.702],
}

REST_ARM_ANGLES = [
    math.radians(20.0),
    math.radians(62.0),
    math.radians(-48.0),
    math.radians(-16.0),
]


class YouBot:
    def __init__(self, on_telemetry: Optional[Callable[[dict], None]] = None,
                 host: str = 'localhost', port: int = 23000):
        self.on_telemetry = on_telemetry
        self.host = host
        self.port = port
        self._lock = threading.RLock()
        self._mission_lock = threading.RLock()
        self._wheel_angles = {'fl': 0.0, 'fr': 0.0, 'rl': 0.0, 'rr': 0.0}
        self._last_raw_bgr = None
        self._last_cam_grab_t = 0.0
        self._mech_mode = C.MECHANISM_MODE
        self._cur_z_m = C.Z_LIFT_TRAVEL
        self._cur_slide_m = 0.0
        self.hw_bridge = ArduinoUnoQBridge()

        if RemoteAPIClient is None:
            raise RuntimeError("coppeliasim-zmqremoteapi-client is not installed. Run: pip install coppeliasim-zmqremoteapi-client")
        self.client = RemoteAPIClient(host, port)
        self.sim = self.client.require('sim')

        with self._lock:
            self._ensure_kinematic_robot_root()
            if self.sim.getSimulationState() == self.sim.simulation_stopped:
                print("[bot] Starting simulation in CoppeliaSim...")
                self.sim.startSimulation()
                time.sleep(0.4)
            self._grab_handles()

        self.holding_book: Optional[str] = None
        self.table_slot_idx: int = 0
        self.is_busy: bool = False
        self._last_telemetry_t: float = 0.0

        # Move to safe low-CG travel pose on startup
        if self._mech_mode == 'zlift':
            self._move_zlift_and_slide(C.Z_LIFT_TRAVEL, 0.0, duration=0.4)
        else:
            self._set_arm_joint_angles([0.0, 1.45, -2.10, 0.65], duration=0.6)
        self._set_gripper(C.GRIP_OPEN)

        self._push_state('idle', f'LibBot ready ({self._mech_mode} mode).', force=True)
        print(f"[bot] LibBot ready ({self._mech_mode} mode | max speed {C.MAX_LIN_SPEED:.2f} m/s).")

        self._worker_running = True
        self._worker_thread = threading.Thread(target=self._mission_polling_loop, daemon=True)
        self._worker_thread.start()

        self._cam_thread = threading.Thread(target=self._camera_streaming_loop, daemon=True)
        self._cam_thread.start()

    def _ensure_kinematic_robot_root(self):
        bot_name = C.ROBOT_NAME
        bot_h = None
        for p in (f'/{bot_name}', f':/{bot_name}'):
            try:
                bot_h = self.sim.getObject(p)
                break
            except Exception:
                pass
        if bot_h is None:
            return

        try:
            for child_name in (
                f'{bot_name}_Chassis', f'{bot_name}_Mesh',
                'Wheel_FL', 'Wheel_FR', 'Wheel_RL', 'Wheel_RR',
                'Arm_Turret', 'Arm_Upper_L1', 'Arm_Forearm_L2', 'Arm_Wrist_Gripper',
                'Z_Carriage', 'Puller_Tray', 'ESP32_CAM', 'UVC_Cam'
            ):
                for cp in (f'/{bot_name}/{child_name}', f'/{child_name}', f':/{child_name}'):
                    try:
                        ch = self.sim.getObject(cp)
                        if self.sim.getObjectType(ch) == self.sim.object_shape_type:
                            self.sim.setObjectInt32Param(ch, self.sim.shapeintparam_static, 1)
                            self.sim.setObjectInt32Param(ch, self.sim.shapeintparam_respondable, 0)
                            self.sim.resetDynamicObject(ch)
                    except Exception:
                        pass
        except Exception:
            pass

        if self.sim.getObjectType(bot_h) == self.sim.object_dummy_type:
            return

        was_running = (self.sim.getSimulationState() != self.sim.simulation_stopped)
        if was_running:
            try:
                self.sim.stopSimulation()
                time.sleep(0.5)
            except Exception:
                pass

        try:
            bot_pos = list(self.sim.getObjectPosition(bot_h, -1))
            bot_orient = list(self.sim.getObjectOrientation(bot_h, -1))
            self.sim.setObjectAlias(bot_h, f'{bot_name}_Chassis')
            self.sim.setObjectInt32Param(bot_h, self.sim.shapeintparam_static, 1)
            self.sim.setObjectInt32Param(bot_h, self.sim.shapeintparam_respondable, 0)

            root_d = self.sim.createDummy(0.001)
            self.sim.setObjectAlias(root_d, bot_name)
            self.sim.setObjectPosition(root_d, -1, bot_pos)
            self.sim.setObjectOrientation(root_d, -1, bot_orient)
            self.sim.setObjectParent(bot_h, root_d, True)

            for comp_name in [
                'rollingJoint_fl', 'rollingJoint_fr', 'rollingJoint_rl', 'rollingJoint_rr',
                'z_lift_joint', 'arm_yaw', 'ref', 'Drop_Spot', f'{bot_name}_Mesh'
            ]:
                for cp in (f'/{bot_name}_Chassis/{comp_name}', f':/{comp_name}', f'/{comp_name}'):
                    try:
                        comp_h = self.sim.getObject(cp)
                        self.sim.setObjectParent(comp_h, root_d, True)
                        break
                    except Exception:
                        continue
        except Exception as e:
            print(f"[bot] Error converting robot root: {e}")

    def _find_one(self, names: list[str]) -> Optional[int]:
        bot_name = C.ROBOT_NAME
        for name in names:
            for p in (
                f'/{bot_name}/{name}', f':/{name}', f'/{name}',
                f'/{bot_name}/Z_Carriage/{name}',
                f'/{bot_name}/Puller_Tray/{name}',
                f'/{bot_name}/Arm_Wrist_Gripper/{name}',
                f'/{bot_name}/Arm_Turret/{name}',
                f'/{bot_name}/Arm_Upper_L1/{name}',
                f'/{bot_name}/Arm_Forearm_L2/{name}',
            ):
                try:
                    return self.sim.getObject(p)
                except Exception:
                    continue
        return None

    def _grab_handles(self):
        bot_name = C.ROBOT_NAME
        try:
            self.bot = self.sim.getObject(f'/{bot_name}')
        except Exception:
            self.bot = self.sim.getObject(f':/{bot_name}')

        self.ref = self._find_one(['ref']) or self.bot
        self.palm = self._find_one(['palm'])
        self.tip = self._find_one(['tip']) or self.palm
        self.wheels = {
            'fl': self._find_one(['rollingJoint_fl']),
            'fr': self._find_one(['rollingJoint_fr']),
            'rl': self._find_one(['rollingJoint_rl']),
            'rr': self._find_one(['rollingJoint_rr']),
        }
        self.fingers = {
            'l': self._find_one(['finger_l']),
            'r': self._find_one(['finger_r']),
        }

        # Check for new Z-Lift joints first
        z_j = self._find_one(['z_lift_joint'])
        s_j = self._find_one(['puller_slide_joint'])
        if z_j is not None and s_j is not None:
            self._mech_mode = 'zlift'
            self.zlift_joints = {'z': z_j, 'slide': s_j}
            self.arm_joints = {}
        else:
            # Graceful fallback to legacy 4-DOF joints
            self._mech_mode = '4dof'
            self.zlift_joints = {}
            self.arm_joints = {
                'yaw':      self._find_one(['arm_yaw']),
                'shoulder': self._find_one(['arm_shoulder']),
                'elbow':    self._find_one(['arm_elbow']),
                'wrist':    self._find_one(['arm_wrist']),
            }
            missing = [k for k, v in self.arm_joints.items() if v is None]
            if missing or self.palm is None:
                raise RuntimeError(f"Robot adhoora hai, missing joints: {missing}")

        self.gripper_cam = self._find_one(['gripper_cam'])
        try:
            self.drop_table = self.sim.getObject(C.DROP_TABLE)
        except Exception:
            self.drop_table = None

    def _load_book_matrices(self) -> dict:
        if os.path.isfile(BOOK_MATRICES_FILE):
            try:
                with open(BOOK_MATRICES_FILE, 'r', encoding='utf-8') as f:
                    return json.load(f)
            except Exception:
                pass
        return {}

    def _push_state(self, state: str, detail: str = '', progress: float = 0.0, force: bool = False):
        now_t = time.time()
        if not force and (now_t - self._last_telemetry_t < 0.25):
            return
        self._last_telemetry_t = now_t

        payload = {
            'state': state,
            'detail': detail,
            'position': [0.0, 0.0],
            'yaw': 0.0,
            'holding': self.holding_book,
            'progress': round(progress, 2),
            'log': [detail] if detail else [],
        }
        try:
            with self._lock:
                pos = self.sim.getObjectPosition(self.bot, -1)
                yaw = self._get_yaw()
            payload['position'] = [round(pos[0], 2), round(pos[1], 2)]
            payload['yaw'] = round(yaw, 2)
        except Exception:
            pass

        try:
            db.set_robot_state(payload)
        except Exception:
            pass

        if self.on_telemetry:
            try:
                self.on_telemetry(payload)
            except Exception:
                pass

    def _get_yaw(self) -> float:
        try:
            with self._lock:
                orient = self.sim.getObjectOrientation(self.bot, -1)
            return float(orient[2])
        except Exception:
            return 0.0

    def _find_object(self, name: str) -> int | None:
        name_clean = name.strip()
        code_up = name_clean.upper().replace('BOOK_', '')
        candidates = [
            f'/{code_up}', f'/Book_{code_up}',
            f'/Cupboard_1/{code_up}', f'/Cupboard_1/Book_{code_up}',
            f'/Cupboard_2/{code_up}', f'/Cupboard_2/Book_{code_up}',
            f'/{name_clean}', f':/{code_up}', f':/Book_{code_up}',
        ]
        with self._lock:
            for p in candidates:
                try:
                    h = self.sim.getObject(p)
                    if self.sim.getObjectType(h) == self.sim.object_shape_type:
                        return h
                except Exception:
                    continue
            for p in candidates:
                try:
                    return self.sim.getObject(p)
                except Exception:
                    continue
        return None

    def _target_position(self, target: str) -> list[float]:
        if target in ('Drop_Table', '/Drop_Table', 'Drop_Spot', '/Drop_Spot'):
            return [-1.7300, float(C.TABLE_APPROACH_Y), 0.2820]
        if target in ('Cupboard_1', '/Cupboard_1'):
            return [1.7405, 0.3510, 0.3575]
        if target in ('Cupboard_2', '/Cupboard_2'):
            return [1.7405, -0.5290, 0.3575]

        code = target.strip().upper().replace('BOOK_', '')
        h = self._find_object(code)
        if h is not None:
            try:
                with self._lock:
                    pos = self.sim.getObjectPosition(h, -1)
                if math.hypot(pos[0], pos[1]) > 0.25:
                    return list(pos)
            except Exception:
                pass

        return list(HOME_BOOK_CENTERS_M.get(code, [1.7405, 0.2310, 0.3575]))

    def drive_to(self, gx: float, gy: float, gyaw: float = 0.0, timeout: float = C.NAV_TIMEOUT) -> bool:
        """
        Smoothly drives /LibBot to (gx, gy, gyaw) using trapezoidal acceleration
        limiting (LIN_ACCEL = 1.80 m/s^2, MAX_LIN_SPEED = 0.90 m/s) so 1.0 kg books
        never cause braking toppling or L298N current spikes.
        """
        t0 = time.time()
        self._push_state('driving', f'Driving to ({gx:.2f}, {gy:.2f})...', progress=0.25, force=True)

        dt = 0.025
        last_step_t = time.time()
        last_log_t = 0.0
        cur_vx_w, cur_vy_w, cur_wz = 0.0, 0.0, 0.0

        try:
            with self._lock:
                if self.sim.getSimulationState() == self.sim.simulation_stopped:
                    self.sim.startSimulation()
                    time.sleep(0.2)
        except Exception:
            pass

        try:
            while time.time() - t0 < timeout:
                now_t = time.time()
                step_dt = min(0.06, max(0.015, now_t - last_step_t))
                last_step_t = now_t

                with self._lock:
                    cur_pos = self.sim.getObjectPosition(self.bot, -1)
                    cur_yaw = self._get_yaw()

                    dx = gx - cur_pos[0]
                    dy = gy - cur_pos[1]
                    dist = math.hypot(dx, dy)
                    dyaw = math.atan2(math.sin(gyaw - cur_yaw), math.cos(gyaw - cur_yaw))

                    if now_t - last_log_t > 1.0:
                        last_log_t = now_t
                        print(f"[bot] Moving: dist={dist:.2f}m | v={math.hypot(cur_vx_w, cur_vy_w):.2f} m/s")

                    if dist < C.POS_TOLERANCE and abs(dyaw) < C.YAW_TOLERANCE:
                        self.sim.setObjectPosition(self.bot, -1, [gx, gy, cur_pos[2]])
                        self.sim.setObjectOrientation(self.bot, -1, [0.0, 0.0, gyaw])
                        self._stop_wheels()
                        self._push_state('idle', f'Arrived at ({gx:.2f}, {gy:.2f}).', progress=0.4, force=True)
                        return True

                    # Trapezoidal velocity profiling (anti-topple acceleration saturation)
                    nx, cur_vx_w = K.trapezoidal_step(cur_pos[0], gx, cur_vx_w, C.MAX_LIN_SPEED, C.LIN_ACCEL, step_dt)
                    ny, cur_vy_w = K.trapezoidal_step(cur_pos[1], gy, cur_vy_w, C.MAX_STRAFE_SPEED, C.LIN_ACCEL, step_dt)
                    v_tot = math.hypot(cur_vx_w, cur_vy_w)
                    if v_tot > C.MAX_LIN_SPEED:
                        scale = C.MAX_LIN_SPEED / v_tot
                        cur_vx_w *= scale
                        cur_vy_w *= scale
                        nx = cur_pos[0] + cur_vx_w * step_dt
                        ny = cur_pos[1] + cur_vy_w * step_dt
                    _, cur_wz = K.trapezoidal_step(0.0, dyaw, cur_wz, C.MAX_ROT_SPEED, C.ROT_ACCEL, step_dt)
                    nyaw = cur_yaw + cur_wz * step_dt

                    cos_y, sin_y = math.cos(cur_yaw), math.sin(cur_yaw)
                    vx_b =  cur_vx_w * cos_y + cur_vy_w * sin_y
                    vy_b = -cur_vx_w * sin_y + cur_vy_w * cos_y

                    # Forward to real Arduino UNO Q 2GB if connected
                    self.hw_bridge.set_mecanum_vel(vx_b, vy_b, cur_wz)

                    # Spin 4 Mecanum wheels
                    wheel_speeds = K.mecanum_wheel_speeds(vx_b, vy_b, cur_wz)
                    for k_name, val in wheel_speeds.items():
                        try:
                            w_h = self.wheels.get(k_name)
                            if w_h is not None:
                                self._wheel_angles[k_name] = self._wheel_angles.get(k_name, 0.0) + val * step_dt
                                self.sim.setJointPosition(w_h, self._wheel_angles[k_name])
                        except Exception:
                            pass

                    try:
                        self.sim.setObjectPosition(self.bot, -1, [nx, ny, cur_pos[2]])
                        self.sim.setObjectOrientation(self.bot, -1, [0.0, 0.0, nyaw])
                    except Exception as e:
                        print(f"[bot] [nav warn] setObjectPosition error: {e}")

                self._push_state('driving', f'Driving to ({gx:.2f}, {gy:.2f})...', progress=0.3)
                time.sleep(dt)

            print(f"[bot] [nav] timeout: ({gx:.2f},{gy:.2f}) tak nahi pahuncha.")
            return False
        finally:
            self._stop_wheels()

    def _stop_wheels(self):
        self.hw_bridge.set_mecanum_vel(0.0, 0.0, 0.0)
        with self._lock:
            for w in self.wheels.values():
                if w is not None:
                    try:
                        self.sim.setJointTargetVelocity(w, 0.0)
                    except Exception:
                        pass

    def navigate_to(self, target: str) -> bool:
        pos = self._target_position(target)
        print(f"[bot] '{target}' ki taraf ({pos[0]:.2f}, {pos[1]:.2f}).")

        if target in ('Drop_Table', '/Drop_Table', 'Drop_Spot', '/Drop_Spot') or pos[0] < -0.5:
            gx = -1.3500
            gy = float(C.TABLE_APPROACH_Y)
            target_yaw = math.pi
        else:
            gx = pos[0] - C.APPROACH_STANDOFF
            gy = pos[1]
            target_yaw = 0.0

        return self.drive_to(gx, gy, target_yaw)

    def _move_zlift_and_slide(self, target_z_m: float, target_slide_m: float, duration: float = 0.8):
        """Move NEMA 17 Z-lift and MG996R horizontal slide smoothly within physical limits."""
        z_tgt = max(C.Z_LIFT_MIN, min(C.Z_LIFT_MAX, float(target_z_m)))
        s_tgt = max(0.0, min(C.PULLER_STROKE, float(target_slide_m)))

        self.hw_bridge.set_zlift_mm(z_tgt * 1000.0)
        slide_deg = int(15 + (s_tgt / max(1e-6, C.PULLER_STROKE)) * 145)
        self.hw_bridge.set_puller_deg(slide_deg, 110)

        dt = 0.03
        steps = max(5, int(duration / dt))
        vz, vs = 0.0, 0.0
        for _ in range(steps):
            self._cur_z_m, vz = K.trapezoidal_step(self._cur_z_m, z_tgt, vz, C.Z_LIFT_MAX_VEL, C.Z_LIFT_ACCEL, dt)
            self._cur_slide_m, vs = K.trapezoidal_step(self._cur_slide_m, s_tgt, vs, C.PULLER_MAX_VEL, 1.0, dt)
            if self._mech_mode == 'zlift':
                with self._lock:
                    try:
                        self.sim.setJointTargetPosition(self.zlift_joints['z'], self._cur_z_m - C.Z_LIFT_MIN)
                        self.sim.setJointPosition(self.zlift_joints['z'], self._cur_z_m - C.Z_LIFT_MIN)
                        self.sim.setJointTargetPosition(self.zlift_joints['slide'], self._cur_slide_m)
                        self.sim.setJointPosition(self.zlift_joints['slide'], self._cur_slide_m)
                    except Exception:
                        pass
            time.sleep(dt)
        self._cur_z_m, self._cur_slide_m = z_tgt, s_tgt

    def _set_arm_joint_angles(self, angles: list[float], duration: float = 0.8):
        if not angles or len(angles) != 4 or not self.arm_joints:
            return
        yaw, th1, th2, th3 = angles
        targets = [
            yaw - REST_ARM_ANGLES[0],
            -(th1 - REST_ARM_ANGLES[1]),
            -(th2 - REST_ARM_ANGLES[2]),
            -(th3 - REST_ARM_ANGLES[3]),
        ]
        joints = [self.arm_joints['yaw'], self.arm_joints['shoulder'],
                  self.arm_joints['elbow'], self.arm_joints['wrist']]
        steps = max(5, int(duration / 0.03))
        for step in range(steps):
            frac = (step + 1) / steps
            with self._lock:
                for j_h, tgt in zip(joints, targets):
                    if j_h is None:
                        continue
                    try:
                        cur = self.sim.getJointPosition(j_h)
                        new_v = cur + (tgt - cur) * frac
                        self.sim.setJointTargetPosition(j_h, new_v)
                        self.sim.setJointPosition(j_h, new_v)
                    except Exception:
                        pass
            time.sleep(0.03)

    def _set_gripper(self, open_gap: float):
        grip_deg = 110 if open_gap > 0.02 else 25
        slide_deg = int(15 + (self._cur_slide_m / max(1e-6, C.PULLER_STROKE)) * 145)
        self.hw_bridge.set_puller_deg(slide_deg, grip_deg)

        with self._lock:
            for f_h in self.fingers.values():
                if f_h is not None:
                    try:
                        self.sim.setJointTargetPosition(f_h, open_gap)
                        self.sim.setJointPosition(f_h, open_gap)
                    except Exception:
                        pass
        time.sleep(0.12)

    def pick_book(self, code: str) -> bool:
        """Align Z-lift to shelf height, extend puller, clamp book, and lower to safe carry height."""
        code_up = code.strip().upper().replace('BOOK_', '')
        self._push_state('picking', f"Picking '{code_up}'...", progress=0.55, force=True)
        b_h = self._find_object(code_up)
        if b_h is None:
            print(f"[bot] Book '{code_up}' CoppeliaSim scene me nahi mili.")
            return False

        b_pos = self._target_position(code_up)
        is_table = (b_pos[0] < -0.5)
        is_upper = (b_pos[2] > 0.45)

        self._set_gripper(C.GRIP_OPEN)

        if self._mech_mode == 'zlift':
            target_z = C.Z_LIFT_TABLE if is_table else (C.Z_LIFT_RACK2 if is_upper else C.Z_LIFT_RACK1)
            self._move_zlift_and_slide(target_z, 0.0, duration=0.7)
            self._move_zlift_and_slide(target_z, 0.14, duration=0.5)
        else:
            reach_q = [0.0, 1.30, -1.50, -0.20] if is_table else ([0.0, 1.41, -0.69, 0.08] if is_upper else [0.0, 1.45, -1.35, -0.10])
            self._set_arm_joint_angles(reach_q, duration=0.8)

        self._set_gripper(C.GRIP_MIN_HOLD)

        if self.palm is not None:
            with self._lock:
                try:
                    self.sim.setObjectInt32Param(b_h, self.sim.shapeintparam_static, 1)
                    self.sim.setObjectInt32Param(b_h, self.sim.shapeintparam_respondable, 0)
                    self.sim.resetDynamicObject(b_h)
                    self.sim.setObjectParent(b_h, self.palm, False)
                    self.sim.setObjectPosition(b_h, self.palm, [0.0, 0.0, 0.0])
                    self.sim.setObjectOrientation(b_h, self.palm, [0.0, 0.0, 0.0])
                except Exception:
                    try:
                        self.sim.setObjectParent(b_h, self.palm, True)
                    except Exception:
                        pass

        self.holding_book = code_up

        if self._mech_mode == 'zlift':
            # Lift +3 cm off shelf, retract onto chassis, then lower to 20cm anti-topple travel height!
            lift_z = min(C.Z_LIFT_MAX, target_z + C.LIFT_HEIGHT)
            self._move_zlift_and_slide(lift_z, 0.14, duration=0.3)
            self._move_zlift_and_slide(lift_z, 0.0, duration=0.5)
            self._move_zlift_and_slide(C.Z_LIFT_TRAVEL, 0.0, duration=0.7)
        else:
            self._set_arm_joint_angles([0.0, 1.45, -2.10, 0.65], duration=0.8)

        self._push_state('idle', f"Picked '{code_up}'.", progress=0.65, force=True)
        print(f"[bot] '{code_up}' utha li (safe carry pose).")
        return True

    def place_on_table(self, code: Optional[str] = None) -> bool:
        code_up = (code or self.holding_book or 'AC').strip().upper().replace('BOOK_', '')
        self._push_state('placing', f"Placing '{code_up}' on Drop_Table...", progress=0.85, force=True)
        b_h = self._find_object(code_up)

        if self._mech_mode == 'zlift':
            self._move_zlift_and_slide(C.Z_LIFT_TABLE, 0.0, duration=0.6)
            self._move_zlift_and_slide(C.Z_LIFT_TABLE, 0.14, duration=0.5)
        else:
            self._set_arm_joint_angles([0.0, 1.30, -1.45, -0.15], duration=0.8)

        if b_h is not None:
            with self._lock:
                try:
                    self.sim.setObjectParent(b_h, -1, True)
                    slots = C.TABLE_SLOTS
                    slot_y = float(slots[self.table_slot_idx % len(slots)])
                    self.table_slot_idx += 1
                    target_center = [-1.7300, slot_y, 0.3795]

                    matrices = self._load_book_matrices()
                    saved = matrices.get(code_up)
                    if (saved and 'matrix' in saved and 'center' in saved
                            and len(saved['matrix']) == 12
                            and abs(saved['matrix'][3] - saved['center'][0]) < 0.5):
                        m_table = list(saved['matrix'])
                        c_home = saved['center']
                        m_table[3]  += target_center[0] - c_home[0]
                        m_table[7]  += target_center[1] - c_home[1]
                        m_table[11] += target_center[2] - c_home[2]
                        self.sim.setObjectMatrix(b_h, -1, m_table)
                    else:
                        self.sim.setObjectPosition(b_h, -1, target_center)
                        self.sim.setObjectOrientation(b_h, -1, [0.0, 0.0, 0.0])
                except Exception:
                    pass

        self._set_gripper(C.GRIP_OPEN)
        self.holding_book = None

        if self._mech_mode == 'zlift':
            self._move_zlift_and_slide(C.Z_LIFT_TABLE, 0.0, duration=0.4)
            self._move_zlift_and_slide(C.Z_LIFT_TRAVEL, 0.0, duration=0.6)
        else:
            self._set_arm_joint_angles([0.0, 1.45, -2.10, 0.65], duration=0.8)

        self._push_state('idle', f"Placed '{code_up}' on Drop_Table.", progress=1.0, force=True)
        print(f"[bot] '{code_up}' Drop_Table pe rakh di.")
        return True

    def shelve_book(self, code: Optional[str] = None) -> bool:
        code_up = (code or self.holding_book or 'AC').strip().upper().replace('BOOK_', '')
        self._push_state('placing', f"Shelving '{code_up}'...", progress=0.85, force=True)

        home_pos = HOME_BOOK_CENTERS_M.get(code_up, [1.7405, 0.2310, 0.3575])

        with self._lock:
            cur_x = self.sim.getObjectPosition(self.bot, -1)[0]
        if cur_x < 0.0:
            if self.holding_book != code_up:
                self.pick_book(code_up)
            self.drive_to(home_pos[0] - C.APPROACH_STANDOFF, home_pos[1], 0.0)

        b_h = self._find_object(code_up)
        is_upper = (home_pos[2] > 0.45)

        if self._mech_mode == 'zlift':
            target_z = C.Z_LIFT_RACK2 if is_upper else C.Z_LIFT_RACK1
            self._move_zlift_and_slide(target_z, 0.0, duration=0.7)
            self._move_zlift_and_slide(target_z, 0.14, duration=0.5)
        else:
            reach_q = [0.0, 1.41, -0.69, 0.08] if is_upper else [0.0, 1.45, -1.35, -0.10]
            self._set_arm_joint_angles(reach_q, duration=0.8)

        if b_h is not None:
            with self._lock:
                try:
                    self.sim.setObjectParent(b_h, -1, True)
                    self.sim.setObjectInt32Param(b_h, self.sim.shapeintparam_static, 1)
                    self.sim.setObjectInt32Param(b_h, self.sim.shapeintparam_respondable, 0)
                    self.sim.resetDynamicObject(b_h)
                    matrices = self._load_book_matrices()
                    saved = matrices.get(code_up)
                    if (saved and 'matrix' in saved and len(saved['matrix']) == 12
                            and abs(saved['matrix'][3] - home_pos[0]) < 0.5
                            and abs(saved['matrix'][7] - home_pos[1]) < 0.5):
                        self.sim.setObjectMatrix(b_h, -1, list(saved['matrix']))
                    else:
                        self.sim.setObjectPosition(b_h, -1, home_pos)
                        self.sim.setObjectOrientation(b_h, -1, [0.0, 0.0, 0.0])
                except Exception:
                    pass

        self._set_gripper(C.GRIP_OPEN)
        self.holding_book = None

        if self._mech_mode == 'zlift':
            self._move_zlift_and_slide(target_z, 0.0, duration=0.4)
            self._move_zlift_and_slide(C.Z_LIFT_TRAVEL, 0.0, duration=0.7)
        else:
            self._set_arm_joint_angles([0.0, 1.45, -2.10, 0.65], duration=0.8)

        self._push_state('idle', f"Shelved '{code_up}'.", progress=1.0, force=True)
        print(f"[bot] '{code_up}' wapas cupboard me rakh di.")
        return True

    def reset_scene_books(self):
        with self._mission_lock:
            self.is_busy = True
            try:
                matrices = self._load_book_matrices()
                with self._lock:
                    for code_up, home_pos in HOME_BOOK_CENTERS_M.items():
                        b_h = self._find_object(code_up)
                        if b_h is None:
                            continue
                        try:
                            self.sim.setObjectParent(b_h, -1, True)
                            saved = matrices.get(code_up)
                            if saved and 'matrix' in saved:
                                self.sim.setObjectMatrix(b_h, -1, list(saved['matrix']))
                            else:
                                self.sim.setObjectPosition(b_h, -1, home_pos)
                                self.sim.setObjectOrientation(b_h, -1, [0.0, 0.0, 0.0])
                        except Exception:
                            pass
                    try:
                        dx, dy, dyaw = getattr(C, 'HOME_DOCK_POS', (-0.85, -0.82, 0.0))
                        self.sim.setObjectPosition(self.bot, -1, [dx, dy, 0.0])
                        self.sim.setObjectOrientation(self.bot, -1, [0.0, 0.0, dyaw])
                    except Exception:
                        pass
                self.holding_book = None
                self.table_slot_idx = 0
                if self._mech_mode == 'zlift':
                    self._move_zlift_and_slide(C.Z_LIFT_TRAVEL, 0.0, duration=0.4)
                else:
                    self._set_arm_joint_angles([0.0, 1.45, -2.10, 0.65], duration=0.4)
                self._set_gripper(C.GRIP_OPEN)
                self._push_state('idle', 'Database & 3D scene reset complete. LibBot ready.', progress=0.0, force=True)
            finally:
                self.is_busy = False

    def return_to_dock(self) -> bool:
        """Retract Z-lift & puller to safe travel pose and park cleanly inside Home_Dock."""
        dx, dy, dyaw = getattr(C, 'HOME_DOCK_POS', (-0.85, -0.82, 0.0))
        self._push_state('docking', 'Returning to Home_Dock...', progress=0.95, force=True)
        try:
            if self._mech_mode == 'zlift':
                self._move_zlift_and_slide(C.Z_LIFT_TRAVEL, 0.0, duration=0.45)
            else:
                self._set_arm_joint_angles([0.0, 1.45, -2.10, 0.65], duration=0.45)
            self._set_gripper(C.GRIP_OPEN)
        except Exception:
            pass
        ok = self.drive_to(dx, dy, dyaw)
        self._push_state('idle', 'Docked at Home_Dock. Ready for next command.', progress=1.0, force=True)
        print(f"[bot] Docked at Home_Dock ({dx:.2f}, {dy:.2f}).")
        return ok

    def fetch_book(self, code: str) -> bool:
        with self._mission_lock:
            self.is_busy = True
            try:
                ok = (
                    self.navigate_to(code)
                    and self.pick_book(code)
                    and self.navigate_to('Drop_Table')
                    and self.place_on_table(code)
                )
                if ok:
                    self.return_to_dock()
                return ok
            finally:
                self.is_busy = False

    def return_book(self, code: str) -> bool:
        with self._mission_lock:
            self.is_busy = True
            try:
                code_up = code.strip().upper().replace('BOOK_', '')
                home_pos = HOME_BOOK_CENTERS_M.get(code_up, [1.7405, 0.2310, 0.3575])
                gx = home_pos[0] - C.APPROACH_STANDOFF
                gy = home_pos[1]

                if self.holding_book != code_up:
                    b_pos = self._target_position(code_up)
                    if b_pos[0] > 0.5:
                        print(f"[return] '{code_up}' is already on shelf ({b_pos[0]:.2f}, {b_pos[1]:.2f}); driving to verify & shelve...")
                        if not self.drive_to(gx, gy, 0.0):
                            return False
                        ok = self.shelve_book(code_up)
                        if ok:
                            self.return_to_dock()
                        return ok
                    print(f"[return 1/4] Navigating to Drop_Table for '{code_up}'...")
                    if not self.navigate_to('Drop_Table'):
                        return False
                    print(f"[return 2/4] Picking '{code_up}' from Drop_Table...")
                    if not self.pick_book(code_up):
                        return False

                print(f"[return 3/4] Driving '{code_up}' to Almari slot ({gx:.2f}, {gy:.2f})...")
                if not self.drive_to(gx, gy, 0.0):
                    return False
                print(f"[return 4/4] Shelving '{code_up}'...")
                ok = self.shelve_book(code_up)
                if ok:
                    self.return_to_dock()
                return ok
            finally:
                self.is_busy = False

    def _mission_polling_loop(self):
        while self._worker_running:
            time.sleep(0.25)
            if self.is_busy:
                continue
            try:
                reset_rows = db.q("SELECT v FROM kv WHERE k='reset_scene'")
                if reset_rows and reset_rows[0].get('v') == '1':
                    db.run("INSERT INTO kv (k, v) VALUES ('reset_scene', '0') ON CONFLICT(k) DO UPDATE SET v='0'")
                    self.reset_scene_books()
                    continue

                m = db.next_mission()
                if not m:
                    continue

                mid = m['id']
                kind = m['kind']
                code = m['book_code']
                db.claim_mission(mid)

                if kind == 'fetch':
                    ok = self.fetch_book(code)
                elif kind == 'return':
                    ok = self.return_book(code)
                else:
                    ok = False

                db.complete_mission(mid, ok, 'Autonomous Web Kiosk Execution')
            except Exception as e:
                print(f"[worker warn] {e}")

    def _camera_streaming_loop(self):
        while getattr(self, '_worker_running', True):
            try:
                self.capture_frame()
            except Exception:
                pass
            time.sleep(0.15)

    def capture_frame(self, sim_instance=None) -> bytes:
        bgr = None
        now_t = time.time()

        if getattr(self, 'gripper_cam', None) is not None and (now_t - self._last_cam_grab_t > 0.4):
            self._last_cam_grab_t = now_t
            try:
                with self._lock:
                    try:
                        self.sim.handleVisionSensor(self.gripper_cam)
                    except Exception:
                        pass
                    raw_img, res = self.sim.getVisionSensorImg(self.gripper_cam)
                if raw_img and res and res[0] > 0 and res[1] > 0:
                    import cv2
                    import numpy as np
                    arr = np.frombuffer(raw_img, dtype=np.uint8).reshape((res[1], res[0], 3))
                    arr = cv2.flip(arr, 0)
                    self._last_raw_bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
            except Exception:
                pass

        if self._last_raw_bgr is not None:
            bgr = self._last_raw_bgr.copy()
        else:
            bgr = self._render_synthetic_pov()

        try:
            import cv2
            ih, iw = bgr.shape[:2]
            cx, cy = iw // 2, ih // 2
            cv2.drawMarker(bgr, (cx, cy), (0, 255, 0), markerType=cv2.MARKER_CROSS, markerSize=20, thickness=1)
            cv2.rectangle(bgr, (cx - 55, cy - 55), (cx + 55, cy + 55), (0, 255, 0), 1, lineType=cv2.LINE_AA)
            cv2.putText(bgr, 'UNO-Q UVC CAM POV | 30 FPS', (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 0), 1, cv2.LINE_AA)
            status_lbl = f'HOLDING: {self.holding_book}' if self.holding_book else ('AIMING: SHELF' if self.is_busy else 'STATUS: STANDBY IDLE')
            cv2.putText(bgr, status_lbl, (10, ih - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 255, 255), 1, cv2.LINE_AA)
            _, buf = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 85])
            frame_bytes = buf.tobytes()
            frame_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'latest_frame.jpg')
            with open(frame_path, 'wb') as f:
                f.write(frame_bytes)
            return frame_bytes
        except Exception:
            return b''

    def _render_synthetic_pov(self):
        import cv2
        import numpy as np
        w, h = 320, 240
        img = np.zeros((h, w, 3), dtype=np.uint8)
        img[:] = (28, 30, 26)
        cx, cy = w // 2, h // 2
        cv2.line(img, (0, h), (cx - 20, cy + 40), (45, 50, 42), 2)
        cv2.line(img, (w, h), (cx + 20, cy + 40), (45, 50, 42), 2)
        cv2.line(img, (cx - 8, h), (cx - 4, cy + 40), (10, 160, 240), 2)
        cv2.rectangle(img, (cx - 70, cy - 40), (cx + 70, cy + 40), (60, 65, 55), -1)
        return img


LibBot = YouBot