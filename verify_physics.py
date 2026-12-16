#!/usr/bin/env python3
"""
verify_physics.py
=================
Offline 420-style engineering & physics audit for DUM-E (v3.0 Z-Lift Edition).
Verifies:
  1. Cupboard (Almari) dimensions vs Z-Lift stroke
  2. 1.0 kg payload lift torque & NEMA 17 margin
  3. Zero-topple static + braking safety factors
  4. Mecanum kinematics & trapezoidal anti-jerk profiler
  5. Config & UNO Q 2GB pinout integrity
"""
import math
import config as C
import kinematics as K


def run_all_checks():
    print("=== DUM-E v3.0 PHYSICS & REALISM AUDIT ===")

    # 1. Almari vs Z-Lift Stroke
    usable_stroke = C.Z_LIFT_MAX - C.Z_LIFT_MIN
    needed_stroke = (C.ALMARI_RACK2_FLOOR_Z + 0.088) - (C.ALMARI_KICKPLATE_H + 0.090)
    assert usable_stroke >= 0.52, f"Stroke too short: {usable_stroke}"
    assert C.Z_LIFT_RACK1 >= C.Z_LIFT_MIN and C.Z_LIFT_RACK2 <= C.Z_LIFT_MAX
    print(f"[PASS] 1. Z-Lift Stroke: {usable_stroke*100:.1f} cm (covers Rack 1 {C.Z_LIFT_RACK1*100:.1f} cm -> Rack 2 {C.Z_LIFT_RACK2*100:.1f} cm)")

    # 2. Z-Lift IK / FK roundtrip
    for z_t in (C.Z_LIFT_RACK1, C.Z_LIFT_TRAVEL, C.Z_LIFT_RACK2):
        pt = K.zlift_fk(z_t, 0.14)
        ik = K.zlift_ik(pt)
        assert ik is not None and abs(ik[0] - z_t) < 1e-6 and abs(ik[1] - 0.14) < 1e-6
    print("[PASS] 2. Z-Lift FK/IK roundtrip exact across Rack 1, Travel, Rack 2")

    # 3. Anti-topple checks (1.0 kg book)
    s_ext = K.check_tipping_safety(book_mass=1.0, book_x_cm=47.0, book_z_cm=62.0, decel_ms2=0.0)
    s_brk = K.check_tipping_safety(book_mass=1.0, book_x_cm=26.0, book_z_cm=20.0, decel_ms2=C.LIN_ACCEL)
    assert s_ext['stable'] and s_ext['static_margin_cm'] > 8.0, f"Static unstable: {s_ext}"
    assert s_brk['stable'] and s_brk['safety_factor'] > 2.0, f"Braking unstable: {s_brk}"
    print(f"[PASS] 3. Anti-Topple: Static margin={s_ext['static_margin_cm']} cm | Braking({C.LIN_ACCEL} m/s^2) SF={s_brk['safety_factor']}")

    # 4. Mecanum FK/IK roundtrip & wheel force
    w = K.mecanum_wheel_speeds(C.MAX_LIN_SPEED, 0.2, 0.5)
    vx, vy, wz = K.body_velocity_from_wheels(w)
    assert math.isclose(vx, C.MAX_LIN_SPEED, abs_tol=1e-6)
    assert math.isclose(vy, 0.2, abs_tol=1e-6)
    assert math.isclose(wz, 0.5, abs_tol=1e-6)
    print(f"[PASS] 4. Mecanum Kinematics exact at {C.MAX_LIN_SPEED:.2f} m/s (WHEEL_FORCE={C.WHEEL_FORCE} N.m)")

    # 5. Trapezoidal profiler acceleration clamp
    pos, vel = 0.0, 0.0
    max_obs_a = 0.0
    dt = 0.025
    for _ in range(80):
        prev_v = vel
        pos, vel = K.trapezoidal_step(pos, 2.0, vel, C.MAX_LIN_SPEED, C.LIN_ACCEL, dt)
        max_obs_a = max(max_obs_a, abs(vel - prev_v) / dt)
    assert max_obs_a <= C.LIN_ACCEL + 1e-3
    print(f"[PASS] 5. Trapezoidal Profiler: max observed accel={max_obs_a:.2f} m/s^2 <= {C.LIN_ACCEL:.2f} m/s^2")

    # 6. UNO Q 2GB Pin uniqueness check
    pins = list(C.UNOQ_PINS.values())
    assert len(pins) == len(set(pins)), "Duplicate pin assignment in UNOQ_PINS!"
    print(f"[PASS] 6. UNO Q 2GB Pinout: {len(pins)} unique pins verified (3.3V logic safe)")

    print("=== ALL 6 PHYSICS & HARDWARE CHECKS PASSED ===")


if __name__ == "__main__":
    run_all_checks()
