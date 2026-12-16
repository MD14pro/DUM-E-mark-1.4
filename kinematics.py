"""
kinematics.py
=============
Pure kinematics, velocity profiling & anti-topple physics checks.
Can be imported and tested offline without CoppeliaSim.

Supports:
  1. Vertical Z-Lift + Horizontal Puller Kinematics (`zlift_fk`, `zlift_ik`)
  2. Mecanum Holonomic Drive Kinematics (`mecanum_wheel_speeds`, `body_velocity_from_wheels`)
  3. Trapezoidal / S-Curve Velocity Profiling (eliminates derivative kick & braking tip)
  4. Real-Time Static & Braking Tipping Safety Verifier (`check_tipping_safety`)
  5. Legacy 4-DOF Planar Arm Kinematics (`arm_fk`, `arm_ik`) for backward compatibility
"""
from __future__ import annotations
import math
from typing import Optional, Sequence
import numpy as np
import config as C


def zlift_fk(z_lift: float, x_slide: float) -> np.ndarray:
    """(z_lift_m, x_slide_m) -> grasp point [x, y, z] in robot base frame."""
    z_c = max(C.Z_LIFT_MIN, min(C.Z_LIFT_MAX, float(z_lift)))
    x_s = max(0.0, min(C.PULLER_STROKE, float(x_slide)))
    return np.array([C.PULLER_X_ORIGIN + x_s, 0.0, z_c], dtype=float)


def zlift_ik(p: Sequence[float]) -> Optional[tuple[float, float]]:
    """
    Target [x, y, z] in robot base frame -> (z_lift_m, x_slide_m).
    Returns None if target is outside physical Z-Lift stroke or puller reach.
    """
    x, _, z = float(p[0]), float(p[1]), float(p[2])
    x_slide = x - C.PULLER_X_ORIGIN
    if z < C.Z_LIFT_MIN - 0.02 or z > C.Z_LIFT_MAX + 0.02:
        return None
    if x_slide < -0.02 or x_slide > C.PULLER_STROKE + 0.02:
        return None
    z_clamped = max(C.Z_LIFT_MIN, min(C.Z_LIFT_MAX, z))
    x_clamped = max(0.0, min(C.PULLER_STROKE, x_slide))
    return (z_clamped, x_clamped)


def trapezoidal_step(cur: float, target: float, cur_vel: float,
                     max_vel: float, max_accel: float, dt: float) -> tuple[float, float]:
    """
    Advance 1D state with acceleration & velocity saturation.
    Prevents sudden step-input jerks on 1.0 kg book payloads and L298N drivers.
    """
    if dt <= 0.0:
        return cur, 0.0
    err = target - cur
    if abs(err) < 1e-4 and abs(cur_vel) < 1e-3:
        return target, 0.0

    d_stop = (cur_vel * cur_vel) / (2.0 * max(1e-6, max_accel))
    direction = 1.0 if err >= 0.0 else -1.0

    if abs(err) <= d_stop + 1e-4 and (cur_vel * direction) > 0.0:
        dv = max_accel * dt
        new_vel = 0.0 if abs(cur_vel) <= dv else cur_vel - math.copysign(dv, cur_vel)
    else:
        desired_vel = direction * min(max_vel, math.sqrt(2.0 * max_accel * abs(err)))
        dv_max = max_accel * dt
        dv = max(-dv_max, min(dv_max, desired_vel - cur_vel))
        new_vel = cur_vel + dv

    new_vel = max(-max_vel, min(max_vel, new_vel))
    new_pos = cur + new_vel * dt

    if (direction > 0.0 and new_pos > target) or (direction < 0.0 and new_pos < target):
        new_pos = target
        new_vel = 0.0

    return new_pos, new_vel


def check_tipping_safety(book_mass: float = C.BOOK_MASS,
                         book_x_cm: float = 26.0,
                         book_z_cm: float = 20.0,
                         decel_ms2: float = C.LIN_ACCEL) -> dict:
    """
    Compute longitudinal Center of Gravity (origin at rear edge of 35cm chassis)
    and verify static + braking tipping safety factor about the front axle (x = 32 cm).
    """
    front_axle_x = 32.0
    parts = [
        (2.20, 17.5,  6.0),        # Chassis + 4x Johnson motors + 4x 80mm Mecanum wheels
        (1.30, 17.5, 35.0),        # Dual 600mm rods + T8 screw + NEMA 17
        (0.45,  5.0, 10.0),        # Rear 3S 30C LiPo counterweight + UNO Q 2GB
        (0.50, 25.0, book_z_cm),   # Z-carriage + puller + gripper
        (book_mass, book_x_cm, book_z_cm),
    ]
    total_mass = sum(m for m, _, _ in parts)
    x_cg = sum(m * x for m, x, _ in parts) / total_mass
    z_cg = sum(m * z for m, _, z in parts) / total_mass

    m_restore = total_mass * 9.81 * ((front_axle_x - x_cg) / 100.0)
    m_brake = total_mass * abs(decel_ms2) * (z_cg / 100.0)
    sf = (m_restore / m_brake) if m_brake > 1e-6 else float('inf')

    return {
        'total_mass_kg': round(total_mass, 3),
        'cg_x_cm': round(x_cg, 2),
        'cg_z_cm': round(z_cg, 2),
        'static_margin_cm': round(front_axle_x - x_cg, 2),
        'restore_nm': round(m_restore, 3),
        'brake_nm': round(m_brake, 3),
        'safety_factor': round(sf, 2) if math.isfinite(sf) else 999.0,
        'stable': (x_cg < front_axle_x) and (m_restore > m_brake),
    }


def mecanum_wheel_speeds(vx: float, vy: float, wz: float) -> dict:
    """Body velocity (m/s, m/s, rad/s) -> wheel angular velocity (rad/s)."""
    k, R = C.MECANUM_K, C.WHEEL_RADIUS
    return {
        'fl': (vx - vy - k * wz) / R,
        'fr': (vx + vy + k * wz) / R,
        'rl': (vx + vy - k * wz) / R,
        'rr': (vx - vy + k * wz) / R,
    }


def body_velocity_from_wheels(w: dict) -> tuple:
    """Inverse mecanum kinematics for odometry/testing."""
    R, k = C.WHEEL_RADIUS, C.MECANUM_K
    vx = R * (w['fl'] + w['fr'] + w['rl'] + w['rr']) / 4.0
    vy = R * (-w['fl'] + w['fr'] + w['rl'] - w['rr']) / 4.0
    wz = R * (-w['fl'] + w['fr'] - w['rl'] + w['rr']) / (4.0 * k)
    return vx, vy, wz


def segment_hits_wall(p0, p1, margin: float = C.WALL_MARGIN) -> bool:
    for t in np.linspace(0.0, 1.0, max(2, int(math.dist(p0, p1) / 0.04))):
        x = p0[0] + (p1[0] - p0[0]) * t
        y = p0[1] + (p1[1] - p0[1]) * t
        for (x0, x1, y0, y1) in C.WALLS:
            if x0 - margin <= x <= x1 + margin and y0 - margin <= y <= y1 + margin:
                return True
    return False


def route(p0, p1) -> list:
    """Waypoints (p1 included). Avoid walls via HUB if needed."""
    if not segment_hits_wall(p0, p1):
        return [tuple(p1)]
    if not segment_hits_wall(p0, C.HUB) and not segment_hits_wall(C.HUB, p1):
        return [C.HUB, tuple(p1)]
    return [tuple(p1)]


# Legacy 4-DOF Arm Kinematics (backward compatibility for older .ttt scenes)
def arm_fk(q: Sequence[float]) -> np.ndarray:
    yaw, t1, t2, t3 = q
    d = (C.ARM_L1 * math.cos(t1) + C.ARM_L2 * math.cos(t1 + t2)
         + C.ARM_L3 * math.cos(t1 + t2 + t3))
    z = (C.Z_SHOULDER + C.ARM_L1 * math.sin(t1) + C.ARM_L2 * math.sin(t1 + t2)
         + C.ARM_L3 * math.sin(t1 + t2 + t3))
    return np.array([d * math.cos(yaw), d * math.sin(yaw), z])


def elbow_point(q: Sequence[float]) -> np.ndarray:
    yaw, t1, _, _ = q
    d = C.ARM_L1 * math.cos(t1)
    return np.array([d * math.cos(yaw), d * math.sin(yaw),
                     C.Z_SHOULDER + C.ARM_L1 * math.sin(t1)])


def wrist_point(q: Sequence[float]) -> np.ndarray:
    yaw, t1, t2, _ = q
    d = C.ARM_L1 * math.cos(t1) + C.ARM_L2 * math.cos(t1 + t2)
    return np.array([d * math.cos(yaw), d * math.sin(yaw),
                     C.Z_SHOULDER + C.ARM_L1 * math.sin(t1) + C.ARM_L2 * math.sin(t1 + t2)])


def _in_limits(q) -> bool:
    for v, k in zip(q, ('yaw', 'th1', 'th2', 'th3')):
        lo, hi = C.ARM_LIMITS[k]
        if v < lo - 1e-6 or v > hi + 1e-6:
            return False
    return True


def arm_ik(p: Sequence[float], phi: float = 0.0) -> Optional[list]:
    x, y, z = float(p[0]), float(p[1]), float(p[2])
    yaw = math.atan2(y, x) if (abs(x) + abs(y)) > 1e-6 else 0.0
    d = math.hypot(x, y)
    wx = d - C.ARM_L3 * math.cos(phi)
    wz = (z - C.Z_SHOULDER) - C.ARM_L3 * math.sin(phi)
    r2 = wx * wx + wz * wz
    r = math.sqrt(r2)
    L1, L2 = C.ARM_L1, C.ARM_L2
    if r > L1 + L2 - 1e-3 or r < abs(L1 - L2) + 1e-3:
        return None
    c = (r2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    m = math.acos(max(-1.0, min(1.0, c)))
    th2 = -m
    th1 = math.atan2(wz, wx) + math.atan2(L2 * math.sin(m), L1 + L2 * math.cos(m))
    th3 = phi - th1 - th2
    q = [yaw, th1, th2, th3]
    return q if _in_limits(q) else None
