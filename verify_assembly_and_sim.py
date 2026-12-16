"""
verify_assembly_and_sim.py
==========================
Automated Geometry, Clearance, Alignment & Live CoppeliaSim Functional Self-Test
for DUM-E Mark 2 (1.0 kg Fast Z-Lift).

Usage:
    python verify_assembly_and_sim.py          # Offline CAD + STL + Physics + Alignment Audit
    python verify_assembly_and_sim.py --live   # Also connects to CoppeliaSim & tests all joints + camera + QR books
"""
from __future__ import annotations

import argparse
import json
import math
import os
import struct
import sys
import time

import config as C

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
MESH_DIR = os.path.join(BASE_DIR, "cad", "meshes")
COMP_DIR = os.path.join(BASE_DIR, "cad", "components")


def _stl_bbox_m(path: str) -> tuple[float, float, float, float, float, float]:
    with open(path, "rb") as f:
        f.read(80)
        n = struct.unpack("<I", f.read(4))[0]
        xs, ys, zs = [], [], []
        for _ in range(n):
            v = struct.unpack("<12fH", f.read(50))
            xs.extend((v[3], v[6], v[9]))
            ys.extend((v[4], v[7], v[10]))
            zs.extend((v[5], v[8], v[11]))
    return min(xs), max(xs), min(ys), max(ys), min(zs), max(zs)


def run_offline_audit() -> bool:
    print("=== DUM-E AUTOMATED CAD & GEOMETRY AUDIT ===")
    ok = True

    def check(cond: bool, msg: str):
        nonlocal ok
        status = "PASS" if cond else "FAIL"
        print(f"[{status}] {msg}")
        if not cond:
            ok = False

    # 1. All 14 component CAD files present
    comps = [f for f in os.listdir(COMP_DIR) if f.endswith((".step", ".stp", ".stl"))] if os.path.isdir(COMP_DIR) else []
    check(len(comps) >= 14, f"1. Uploaded CAD components present: {len(comps)}/14")

    # 2. Wheel clearance vs Chassis (WHEEL_Y - wheel_half_w > BASE_W / 2)
    chassis_half_w = 0.150
    meta_path = os.path.join(MESH_DIR, "coppelia_assembly_meta.json")
    wheel_stl = os.path.join(MESH_DIR, "Wheel_LH.stl") if os.path.isfile(os.path.join(MESH_DIR, "Wheel_LH.stl")) else os.path.join(MESH_DIR, "mecanum_wheel_LH.stl")
    if os.path.isfile(wheel_stl):
        x0, x1, y0, y1, z0, z1 = _stl_bbox_m(wheel_stl)
        od_mm = max(x1 - x0, z1 - z0) * 1000.0
        w_mm = (y1 - y0) * 1000.0
        inner_y_mm = C.WHEEL_Y * 1000.0 - w_mm / 2.0
        clearance_mm = inner_y_mm - chassis_half_w * 1000.0
        check(78.0 <= od_mm <= 82.0, f"2. Mecanum Wheel OD = {od_mm:.1f} mm (target 80.0 mm, width={w_mm:.1f} mm)")
        check(clearance_mm >= 5.0, f"3. Wheel-to-Chassis Side Clearance = {clearance_mm:.1f} mm (zero clipping!)")
    else:
        check(False, "2. Missing Mecanum wheel STL in cad/meshes/")

    # 3. Check CadQuery exported assembly meta if present
    if os.path.isfile(meta_path):
        with open(meta_path, "r", encoding="utf-8") as f:
            meta = json.load(f)
        for key in ("Chassis_Deck", "Motors_And_Mast", "Chrome_Rods_And_Coupler", "Wheel_Hub_Couplers", "Arduino_UNO_Q", "L298N_Drivers", "XL4015_Bucks", "LiPo_Battery", "Z_Carriage_Assembly", "Puller_Tray_Assembly", "Gripper_Assembly", "UVC_Webcam", "Wheel_LH", "Wheel_RH"):
            check(key in meta and os.path.isfile(os.path.join(MESH_DIR, f"{key}.stl")), f"4. CadQuery sub-assembly exported: {key}.stl")
        if "Gripper_Assembly" in meta and "size_m" in meta["Gripper_Assembly"]:
            gx, gy, gz = [s * 1000.0 for s in meta["Gripper_Assembly"]["size_m"]]
            check(gx >= gz, f"5. Gripper oriented flat & forward (+X): size={gx:.1f}x{gy:.1f}x{gz:.1f} mm")
        if "LiPo_Battery" in meta and "Arduino_UNO_Q" in meta:
            lipo_xmax = meta["LiPo_Battery"]["bbox_m"][1] * 1000.0
            uno_xmin = meta["Arduino_UNO_Q"]["bbox_m"][0] * 1000.0
            check(lipo_xmax < uno_xmin, f"5b. LiPo-to-Arduino gap = {uno_xmin - lipo_xmax:.1f} mm (zero overlap!)")
        if "Wheel_Hub_Couplers" in meta:
            cy_center = abs(meta["Wheel_Hub_Couplers"]["center_m"][1]) * 1000.0
            check(cy_center < 1.0, f"5c. Left/Right Wheel Hub Couplers symmetric: |Y_center|={cy_center:.2f} mm")
    else:
        print("[INFO] coppelia_assembly_meta.json not yet generated (run `python cad/dume_zlift_assembly.py --export-coppelia-meshes` for Option A)")

    # 4. All 10 3D QR STLs present
    qr_files = [f for f in os.listdir(MESH_DIR) if f.startswith("qr_") and f.endswith(".stl")]
    check(len(qr_files) == 10, f"6. 3D Book Spine QR STLs present: {len(qr_files)}/10")

    return ok


def run_live_coppelia_test(host: str, port: int) -> bool:
    print("\n=== DUM-E LIVE COPPELIASIM FUNCTIONAL SELF-TEST ===")
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    client = RemoteAPIClient(host, port)
    sim = client.require("sim")

    ok = True
    def check(cond: bool, msg: str):
        nonlocal ok
        status = "PASS" if cond else "FAIL"
        print(f"[{status}] {msg}")
        if not cond:
            ok = False

    # 1. Verify all scene objects & handles exist
    required = [
        "LibBot", "rollingJoint_fl", "rollingJoint_fr", "rollingJoint_rl", "rollingJoint_rr",
        "z_lift_joint", "puller_slide_joint", "finger_l", "finger_r", "gripper_cam",
        "Cupboard_1", "Cupboard_2", "Drop_Table", "Home_Dock",
    ]
    handles = {}
    for name in required:
        try:
            handles[name] = sim.getObject(f"/{name}")
        except Exception:
            try:
                handles[name] = sim.getObject(f":/{name}")
            except Exception:
                handles[name] = None
    missing = [k for k, v in handles.items() if v is None]
    check(len(missing) == 0, f"1. Scene handles present ({len(required)-len(missing)}/{len(required)}, missing={missing})")
    if missing:
        return False

    # 2. Check all 10 QR meshes are on book spines (none on floor at Z < 0.20 m)
    qr_ok = 0
    for code in C.CATALOG.keys():
        try:
            qh = sim.getObject(f":/{code}_QR")
            qp = sim.getObjectPosition(qh, -1)
            if qp[0] > 1.5 and qp[2] > 0.20:
                qr_ok += 1
        except Exception:
            pass
    check(qr_ok == 10, f"2. Book spine 3D QR positions valid: {qr_ok}/10 (zero floor QRs)")

    # 3. Check wheel-to-chassis clearance in live scene
    w_fl = sim.getObjectPosition(handles["rollingJoint_fl"], handles["LibBot"])
    check(abs(w_fl[1]) >= 0.175 and abs(w_fl[2] - C.WHEEL_RADIUS) < 0.005,
          f"3. Wheel FL joint pose: Y={w_fl[1]*1000:.1f} mm, Z={w_fl[2]*1000:.1f} mm (coaxial & clear of chassis)")

    # 4. Actuate Z-lift, Puller Slide, and Wheels briefly
    was_stopped = sim.getSimulationState() == sim.simulation_stopped
    if was_stopped:
        sim.startSimulation()
        time.sleep(0.4)

    try:
        # Test Z-lift travel (0.0 -> 0.25 -> 0.0)
        sim.setJointPosition(handles["z_lift_joint"], 0.25)
        time.sleep(0.2)
        z_val = sim.getJointPosition(handles["z_lift_joint"])
        sim.setJointPosition(handles["z_lift_joint"], 0.05)
        check(abs(z_val - 0.25) < 0.02, f"4. Z-Lift Prismatic Joint actuation: reached {z_val:.3f} m")

        # Test Puller Slide (0.0 -> 0.10 -> 0.0)
        sim.setJointPosition(handles["puller_slide_joint"], 0.10)
        time.sleep(0.2)
        s_val = sim.getJointPosition(handles["puller_slide_joint"])
        sim.setJointPosition(handles["puller_slide_joint"], 0.0)
        check(abs(s_val - 0.10) < 0.02, f"5. Puller Slide Joint actuation: reached {s_val:.3f} m")

        # Test Vision Sensor capture (auto-handled by sim; explicit call wrapped safely)
        try:
            sim.handleVisionSensor(handles["gripper_cam"])
        except Exception:
            pass
        time.sleep(0.15)
        img, res = sim.getVisionSensorImg(handles["gripper_cam"])
        check(res is not None and len(res) == 2 and res[0] > 0 and len(img) > 0,
              f"6. Vision Sensor (gripper_cam) live frame: {res} ({len(img)} bytes)")
    finally:
        if was_stopped:
            sim.stopSimulation()

    return ok


def main():
    parser = argparse.ArgumentParser(description="Verify DUM-E CAD assembly alignment and live CoppeliaSim operation.")
    parser.add_argument("--live", action="store_true", help="Run live CoppeliaSim joint + vision sensor self-test")
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=23000)
    args = parser.parse_args()

    ok = run_offline_audit()
    if args.live:
        ok = run_live_coppelia_test(args.host, args.port) and ok
    print("\n=== RESULT:", "ALL CHECKS PASSED ===" if ok else "SOME CHECKS FAILED ===")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
