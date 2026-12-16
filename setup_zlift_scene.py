"""
setup_zlift_scene.py
====================
Builds the complete DUM-E v3.4 CoppeliaSim 3D scene:
  - Imports articulated CadQuery robot CAD sub-assemblies (`Base_Assembly.stl`,
    `Z_Carriage_Assembly.stl`, `Puller_Tray_Assembly.stl`, `Gripper_Assembly.stl`,
    `UVC_Webcam.stl`, `Wheel_LH.stl`, `Wheel_RH.stl`) when exported via
    `python cad/dume_zlift_assembly.py --export-coppelia-meshes`, or falls back
    seamlessly to built-in high-detail component STLs (`cad/meshes/*.stl`).
  - Builds the rest of the library environment directly in CoppeliaSim:
    Corridor_Track, Drop_Table, 2x Real Almari (2'9" W x 3'00" H), and 10 Books.
  - Every book has a crisp 3D black-on-white QR code STL (`cad/meshes/qr_<CODE>.stl`)
    parented directly on its -X front spine.

Usage:
    python setup_zlift_scene.py
"""
from __future__ import annotations

import argparse
import json
import math
import os
import time

import config as C

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
MESH_DIR = os.path.join(BASE_DIR, 'cad', 'meshes')
QR_DIR = os.path.join(BASE_DIR, 'assets', 'qr')
BOOK_MATRICES_FILE = os.path.join(BASE_DIR, 'book_home_matrices.json')

HOME_BOOK_CENTERS_M: dict[str, list[float]] = {
    # Cupboard_1 (X=1.65..1.95, Y=+0.50, W=0.838m)
    'AC':   [1.740,  0.260, 0.270],
    'EDC':  [1.740,  0.500, 0.270],
    'NT':   [1.740,  0.740, 0.270],
    'ADC':  [1.740,  0.380, 0.702],
    'CS':   [1.740,  0.620, 0.702],
    # Cupboard_2 (X=1.65..1.95, Y=-0.50, W=0.838m)
    'FOC':  [1.740, -0.740, 0.270],
    'RASC': [1.740, -0.500, 0.270],
    'ES':   [1.740, -0.260, 0.270],
    'IOT':  [1.740, -0.620, 0.702],
    'CN':   [1.740, -0.380, 0.702],
}

BOOK_COLORS = {
    'AC':   [0.78, 0.14, 0.14],
    'EDC':  [0.96, 0.42, 0.06],
    'NT':   [0.60, 0.24, 0.60],
    'ADC':  [0.10, 0.38, 0.78],
    'CS':   [0.10, 0.38, 0.78],
    'FOC':  [0.16, 0.58, 0.34],
    'RASC': [0.10, 0.38, 0.78],
    'ES':   [0.60, 0.24, 0.60],
    'IOT':  [0.92, 0.74, 0.20],
    'CN':   [0.16, 0.58, 0.34],
}


def _ensure_assets():
    try:
        from cad.generate_meshes import generate_all_meshes
        if not os.path.isfile(os.path.join(MESH_DIR, 'mecanum_wheel_LH.stl')):
            generate_all_meshes(MESH_DIR)
    except Exception:
        pass
    try:
        from cad.generate_qr import generate_book_qr_textures, generate_book_qr_stls
        if not os.path.isfile(os.path.join(QR_DIR, 'AC.png')):
            generate_book_qr_textures(list(C.CATALOG.keys()), QR_DIR)
        if not os.path.isfile(os.path.join(MESH_DIR, 'qr_AC.stl')):
            generate_book_qr_stls(list(C.CATALOG.keys()), MESH_DIR)
    except Exception:
        pass


def _hide_helper(sim, h: int):
    try:
        layer_param = getattr(sim, 'objintparam_visibility_layer', 10)
        sim.setObjectInt32Param(h, layer_param, 256)
    except Exception:
        pass


def _box(sim, name: str, size, pos, color, parent=-1, static=True, respondable=False, mass=0.2):
    h = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [float(s) for s in size], 0)
    sim.setObjectAlias(h, name)
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, list(color))
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1 if static else 0)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1 if respondable else 0)
    sim.setShapeMass(h, float(mass))
    sim.setObjectPosition(h, -1, [float(v) for v in pos])
    if parent != -1:
        sim.setObjectParent(h, parent, True)
    return h


def _cyl(sim, name: str, size, pos, ori, color, parent=-1, static=True):
    h = sim.createPrimitiveShape(sim.primitiveshape_cylinder, [float(s) for s in size], 0)
    sim.setObjectAlias(h, name)
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, list(color))
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1 if static else 0)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)
    sim.setObjectPosition(h, -1, [float(v) for v in pos])
    sim.setObjectOrientation(h, -1, [float(v) for v in ori])
    if parent != -1:
        sim.setObjectParent(h, parent, True)
    return h


def _stl(sim, name: str, stl_filename: str, pos, ori, color, parent=-1, fallback_size=(0.04, 0.04, 0.04)):
    stl_path = os.path.abspath(os.path.join(MESH_DIR, stl_filename))
    h = None
    if os.path.isfile(stl_path):
        try:
            h = sim.importShape(0, stl_path, 0, 0.0, 1.0)
        except Exception:
            h = None
    if h is None:
        h = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [float(s) for s in fallback_size], 0)
    sim.setObjectAlias(h, name)
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, list(color))
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)
    sim.setObjectPosition(h, -1, [float(v) for v in pos])
    sim.setObjectOrientation(h, -1, [float(v) for v in ori])
    if parent != -1:
        sim.setObjectParent(h, parent, True)
    return h


def _joint(sim, name: str, jtype: int, pos, ori, lo: float | None, hi: float | None, parent: int):
    jm = getattr(sim, 'jointmode_kinematic', getattr(sim, 'jointmode_force', 0))
    h = sim.createJoint(jtype, jm, 0, [0.020, 0.006])
    sim.setObjectAlias(h, name)
    sim.setObjectPosition(h, -1, [float(v) for v in pos])
    sim.setObjectOrientation(h, -1, [float(v) for v in ori])
    if lo is not None and hi is not None:
        sim.setJointInterval(h, False, [float(lo), float(hi - lo)])
    else:
        sim.setJointInterval(h, True, [-math.pi, 2 * math.pi])
    sim.setObjectParent(h, parent, True)
    _hide_helper(sim, h)
    return h


def _clear_old_objects(sim):
    names = [
        'LibBot', 'Cupboard_1', 'Cupboard_2', 'Drop_Table', 'Drop_Spot', 'Home_Dock', 'Corridor_Track',
        'AC', 'EDC', 'NT', 'ADC', 'CS', 'FOC', 'RASC', 'ES', 'IOT', 'CN',
        'Book_AC', 'Book_EDC', 'Book_NT', 'Book_ADC', 'Book_CS',
        'Book_FOC', 'Book_RASC', 'Book_ES', 'Book_IOT', 'Book_CN',
    ]
    for nm in names:
        for p in (f'/{nm}', f':/{nm}'):
            try:
                h = sim.getObject(p)
                try:
                    sim.removeModel(h)
                except Exception:
                    try:
                        sim.removeObjects([h])
                    except Exception:
                        sim.removeObject(h)
            except Exception:
                pass


def build_almari(sim, name: str, cx: float, cy: float):
    """Build exact 2'9" (0.838m) W x 3'00" (0.914m) H 2-rack real Almari."""
    root = sim.createDummy(0.01)
    sim.setObjectAlias(root, name)
    sim.setObjectPosition(root, -1, [cx, cy, 0.0])
    _hide_helper(sim, root)

    wood = [0.56, 0.38, 0.22]
    outer_w = C.ALMARI_OUTER_W
    inner_w = C.ALMARI_INNER_W
    total_h = C.ALMARI_TOTAL_H
    wall_t = (outer_w - inner_w) / 2.0
    depth = 0.30

    _box(sim, f'{name}_WallL', [depth, wall_t, total_h], [cx + depth/2, cy - outer_w/2 + wall_t/2, total_h/2], wood, root)
    _box(sim, f'{name}_WallR', [depth, wall_t, total_h], [cx + depth/2, cy + outer_w/2 - wall_t/2, total_h/2], wood, root)
    _box(sim, f'{name}_Back',  [0.018, outer_w, total_h], [cx + depth - 0.009, cy, total_h/2], wood, root)

    _box(sim, f'{name}_Kickplate', [depth, inner_w, C.ALMARI_KICKPLATE_H],
         [cx + depth/2, cy, C.ALMARI_KICKPLATE_H/2], wood, root)
    div_z = C.ALMARI_KICKPLATE_H + C.ALMARI_RACK1_H + C.ALMARI_DIVIDER_H / 2.0
    _box(sim, f'{name}_Divider', [depth, inner_w, C.ALMARI_DIVIDER_H],
         [cx + depth/2, cy, div_z], wood, root)
    _box(sim, f'{name}_TopLip', [depth, inner_w, C.ALMARI_TOP_LIP_H],
         [cx + depth/2, cy, total_h - C.ALMARI_TOP_LIP_H/2], wood, root)
    return root




def build_home_dock(sim):
    """Build standby parking & charging dock bay on the corridor side."""
    dx, dy, _ = C.HOME_DOCK_POS
    root = sim.createDummy(0.01)
    sim.setObjectAlias(root, 'Home_Dock')
    sim.setObjectPosition(root, -1, [dx, dy, 0.0])
    _hide_helper(sim, root)

    # Flush base pad on Corridor_Track (top at 0.004 m -> pad center 0.007 m, top 0.010 m)
    _box(sim, 'Home_Dock_Pad', [0.52, 0.50, 0.006], [dx, dy, 0.007], [0.14, 0.17, 0.22], root)
    # Glowing cyan guide rails on Left/Right edges
    _box(sim, 'Home_Dock_Rail_L', [0.50, 0.022, 0.014], [dx, dy + 0.24, 0.014], [0.06, 0.72, 0.80], root)
    _box(sim, 'Home_Dock_Rail_R', [0.50, 0.022, 0.014], [dx, dy - 0.24, 0.014], [0.06, 0.72, 0.80], root)
    # Rear charging tower behind bot (-X side)
    _box(sim, 'Home_Dock_Tower', [0.055, 0.44, 0.22], [dx - 0.28, dy, 0.114], [0.18, 0.20, 0.24], root)
    _box(sim, 'Home_Dock_LED',   [0.012, 0.30, 0.024], [dx - 0.25, dy, 0.195], [0.12, 0.90, 0.36], root)
    # Twin brass charging contacts
    _box(sim, 'Home_Dock_Pin_L', [0.020, 0.024, 0.020], [dx - 0.245, dy + 0.06, 0.070], [0.90, 0.72, 0.18], root)
    _box(sim, 'Home_Dock_Pin_R', [0.020, 0.024, 0.020], [dx - 0.245, dy - 0.06, 0.070], [0.90, 0.72, 0.18], root)
    return root


def build_drop_table(sim):
    cx, cy = -1.85, 0.0
    root = sim.createDummy(0.01)
    sim.setObjectAlias(root, 'Drop_Table')
    sim.setObjectPosition(root, -1, [cx, cy, 0.0])
    _hide_helper(sim, root)

    _box(sim, 'Drop_Table_Top', [0.42, 0.72, 0.03], [cx, cy, 0.267], [0.82, 0.77, 0.70], root)
    _box(sim, 'Drop_Table_Base', [0.36, 0.66, 0.25], [cx, cy, 0.125], [0.16, 0.18, 0.20], root)
    _box(sim, 'Drop_Spot', [0.22, 0.22, 0.004], [-1.73, C.TABLE_APPROACH_Y, 0.284], [0.96, 0.42, 0.06], root)
    _box(sim, 'Desktop_PC_Monitor', [0.05, 0.28, 0.22], [cx, -0.16, 0.40], [0.12, 0.14, 0.18], root)
    return root


def _load_cad_assembly_meta() -> dict | None:
    meta_path = os.path.join(MESH_DIR, 'coppelia_assembly_meta.json')
    if not os.path.isfile(meta_path):
        return None
    try:
        with open(meta_path, 'r', encoding='utf-8') as f:
            meta = json.load(f)
        has_colored_base = all(os.path.isfile(os.path.join(MESH_DIR, f'{k}.stl')) for k in ('Chassis_Deck', 'Z_Carriage_Assembly', 'Puller_Tray_Assembly'))
        has_legacy_base = all(os.path.isfile(os.path.join(MESH_DIR, f'{k}.stl')) for k in ('Base_Assembly', 'Z_Carriage_Assembly', 'Puller_Tray_Assembly'))
        if has_colored_base or has_legacy_base:
            return meta
    except Exception:
        pass
    return None


def build_zlift_robot(sim):
    """Build 35x30cm Zero-Topple Z-Lift LibBot from CadQuery sub-assemblies or built-in STLs."""
    root = sim.createDummy(0.005)
    sim.setObjectAlias(root, C.ROBOT_NAME)
    sim.setObjectPosition(root, -1, [0.0, 0.0, 0.0])
    _hide_helper(sim, root)

    ref = sim.createDummy(0.005)
    sim.setObjectAlias(ref, 'ref')
    sim.setObjectPosition(ref, -1, [0.0, 0.0, 0.064])
    sim.setObjectParent(ref, root, True)
    _hide_helper(sim, ref)

    cad_meta = _load_cad_assembly_meta()
    deck_z = 0.064
    deck_t = 0.012
    deck_top = deck_z + deck_t / 2.0  # 0.070 m
    z0 = C.Z_LIFT_MIN
    tray_z = z0 + 0.030

    if cad_meta is not None:
        print("[setup] Importing color-grouped CadQuery robot CAD sub-assemblies...")
        base_parts = [
            ('Chassis_Deck', f'{C.ROBOT_NAME}_Chassis', [0.16, 0.18, 0.22]),
            ('Motors_And_Mast', 'Motors_And_Mast', [0.24, 0.27, 0.32]),
            ('Chrome_Rods_And_Coupler', 'Chrome_Rods_And_Coupler', [0.84, 0.87, 0.90]),
            ('Wheel_Hub_Couplers', 'Wheel_Hub_Couplers', [0.90, 0.70, 0.16]),
            ('Arduino_UNO_Q', 'Arduino_UNO_Q_2GB', [0.04, 0.58, 0.64]),
            ('L298N_Drivers', 'L298N_Drivers', [0.80, 0.12, 0.12]),
            ('XL4015_Bucks', 'XL4015_Bucks', [0.10, 0.40, 0.86]),
            ('LiPo_Battery', 'LiPo_3S_Counterweight', [0.98, 0.56, 0.06]),
        ]
        if 'Chassis_Deck' in cad_meta:
            for key, alias, def_col in base_parts:
                if key in cad_meta and os.path.isfile(os.path.join(MESH_DIR, f'{key}.stl')):
                    col = cad_meta[key].get('color', def_col)
                    _stl(sim, alias, f'{key}.stl', cad_meta[key]['center_m'], [0.0, 0.0, 0.0], col, root)
        elif 'Base_Assembly' in cad_meta:
            _stl(sim, f'{C.ROBOT_NAME}_Chassis', 'Base_Assembly.stl',
                 cad_meta['Base_Assembly']['center_m'], [0.0, 0.0, 0.0], [0.24, 0.26, 0.30], root)
        wheel_lh = 'Wheel_LH.stl' if os.path.isfile(os.path.join(MESH_DIR, 'Wheel_LH.stl')) else 'mecanum_wheel_LH.stl'
        wheel_rh = 'Wheel_RH.stl' if os.path.isfile(os.path.join(MESH_DIR, 'Wheel_RH.stl')) else 'mecanum_wheel_RH.stl'
    else:
        wheel_lh = 'mecanum_wheel_LH.stl'
        wheel_rh = 'mecanum_wheel_RH.stl'

        _box(sim, f'{C.ROBOT_NAME}_Chassis', [0.35, 0.30, deck_t], [0.0, 0.0, deck_z], [0.16, 0.18, 0.22], root)
        _box(sim, 'LiPo_3S_Counterweight', [0.036, 0.105, 0.026], [-0.148, 0.0, deck_top + 0.013], [0.96, 0.42, 0.06], root)
        _box(sim, 'Arduino_UNO_Q_2GB', [0.070, 0.055, 0.014], [-0.065, 0.0, deck_top + 0.007], [0.06, 0.48, 0.55], root)
        for side, sy in [('L', 0.095), ('R', -0.095)]:
            _stl(sim, f'L298N_{side}', 'l298n_driver.stl', [-0.075, sy, deck_top + 0.012], [0, 0, 0],
                 [0.72, 0.14, 0.14], root, fallback_size=(0.043, 0.043, 0.026))
            _box(sim, f'XL4015_{side}', [0.048, 0.024, 0.018], [-0.135, sy, deck_top + 0.009], [0.10, 0.35, 0.72], root)

        _stl(sim, 'NEMA17_Stepper', 'nema17_stepper.stl', [0.0, 0.0, deck_top + 0.024], [0, 0, 0],
             [0.14, 0.14, 0.16], root, fallback_size=(0.042, 0.042, 0.048))
        _cyl(sim, 'Coupler_5x8', [0.019, 0.019, 0.025], [0.0, 0.0, deck_top + 0.056], [0, 0, 0], [0.70, 0.74, 0.78], root)
        _cyl(sim, 'T8_LeadScrew', [0.008, 0.008, 0.555], [0.0, 0.0, deck_top + 0.3325], [0, 0, 0], [0.75, 0.78, 0.82], root)

        for rname, sy in [('L', 0.055), ('R', -0.055)]:
            _box(sim, f'SK8_Mount_{rname}', [0.042, 0.020, 0.032], [0.0, sy, deck_top + 0.016], [0.65, 0.68, 0.72], root)
            _cyl(sim, f'SmoothRod_{rname}', [0.008, 0.008, 0.600], [0.0, sy, deck_top + 0.300], [0, 0, 0], [0.86, 0.88, 0.92], root)

        _box(sim, 'Mast_Top_Crossbar', [0.034, 0.140, 0.016], [0.0, 0.0, deck_top + 0.608], [0.22, 0.24, 0.28], root)

    # 4x 80mm Real Mecanum Wheels
    for wname, wx, wy, stl_w in [
        ('fl',  C.WHEEL_X,  C.WHEEL_Y, wheel_lh),
        ('fr',  C.WHEEL_X, -C.WHEEL_Y, wheel_rh),
        ('rl', -C.WHEEL_X,  C.WHEEL_Y, wheel_rh),
        ('rr', -C.WHEEL_X, -C.WHEEL_Y, wheel_lh),
    ]:
        sign_y = 1.0 if wy > 0 else -1.0
        wz = C.WHEEL_RADIUS
        if cad_meta is None:
            motor_y = wy - sign_y * 0.082
            motor_yaw = 0.0 if sign_y > 0 else math.pi
            _stl(sim, f'Motor_{wname.upper()}', 'johnson_motor.stl', [wx, motor_y, wz], [0.0, 0.0, motor_yaw],
                 [0.28, 0.30, 0.34], root, fallback_size=(0.037, 0.065, 0.037))
            _box(sim, f'Bracket_{wname.upper()}', [0.042, 0.032, 0.012], [wx, motor_y, deck_z - deck_t/2 - 0.006], [0.55, 0.58, 0.62], root)
            _cyl(sim, f'Wheel_Coupler_{wname.upper()}', [0.016, 0.016, 0.024], [wx, sign_y * 0.155, wz], [math.pi/2, 0.0, 0.0], [0.85, 0.68, 0.20], root)

        rj = _joint(sim, f'rollingJoint_{wname}', sim.joint_revolute_subtype,
                    [wx, wy, wz], [-math.pi/2, 0.0, 0.0], None, None, root)
        _stl(sim, f'Wheel_{wname.upper()}', stl_w, [wx, wy, wz], [0.0, 0.0, 0.0],
             [0.14, 0.15, 0.17], rj, fallback_size=(0.080, 0.038, 0.080))

    # Vertical Z-Lift Prismatic Joint (0.155 m -> 0.685 m = 0.530 m stroke)
    z_j = _joint(sim, 'z_lift_joint', sim.joint_prismatic_subtype,
                 [0.025, 0.0, z0], [0.0, 0.0, 0.0], 0.0, C.Z_LIFT_MAX - z0, root)
    if cad_meta is not None:
        carriage = _stl(sim, 'Z_Carriage', 'Z_Carriage_Assembly.stl',
                        cad_meta['Z_Carriage_Assembly']['center_m'], [0.0, 0.0, 0.0], [0.96, 0.42, 0.06], z_j)
        if 'MG996R_Puller' in cad_meta and os.path.isfile(os.path.join(MESH_DIR, 'MG996R_Puller.stl')):
            _stl(sim, 'MG996R_Puller', 'MG996R_Puller.stl',
                 cad_meta['MG996R_Puller']['center_m'], [0.0, 0.0, 0.0], [0.10, 0.10, 0.12], carriage)
    else:
        carriage = _box(sim, 'Z_Carriage', [0.070, 0.140, 0.048], [0.025, 0.0, z0], [0.96, 0.42, 0.06], z_j)
        for btag, sy, bz in [('TL', 0.055, 0.015), ('TR', -0.055, 0.015), ('BL', 0.055, -0.015), ('BR', -0.055, -0.015)]:
            _cyl(sim, f'LM8UU_{btag}', [0.015, 0.015, 0.024], [0.0, sy, z0 + bz], [0, 0, 0], [0.60, 0.62, 0.66], carriage)
        _stl(sim, 'MG996R_Puller', 'mg996r_servo.stl', [0.038, -0.050, z0 + 0.018], [0, 0, 0],
             [0.10, 0.10, 0.12], carriage, fallback_size=(0.040, 0.020, 0.038))

    # Horizontal Puller Slide (Rests flush on Z_Carriage top = z0 + 0.030)
    s_j = _joint(sim, 'puller_slide_joint', sim.joint_prismatic_subtype,
                 [0.085, 0.0, tray_z], [0.0, math.pi/2, 0.0], 0.0, C.PULLER_STROKE, carriage)
    if cad_meta is not None:
        tray = _stl(sim, 'Puller_Tray', 'Puller_Tray_Assembly.stl',
                    cad_meta['Puller_Tray_Assembly']['center_m'], [0.0, 0.0, 0.0], [0.22, 0.25, 0.30], s_j)
        if 'Gripper_Assembly' in cad_meta and os.path.isfile(os.path.join(MESH_DIR, 'Gripper_Assembly.stl')):
            _stl(sim, 'Parallel_Gripper', 'Gripper_Assembly.stl',
                 cad_meta['Gripper_Assembly']['center_m'], [0.0, 0.0, 0.0], [0.78, 0.82, 0.86], tray)
        if 'UVC_Webcam' in cad_meta and os.path.isfile(os.path.join(MESH_DIR, 'UVC_Webcam.stl')):
            _stl(sim, 'UVC_Webcam_Body', 'UVC_Webcam.stl',
                 cad_meta['UVC_Webcam']['center_m'], [0.0, 0.0, 0.0], [0.08, 0.45, 0.90], tray)
    else:
        tray = _box(sim, 'Puller_Tray', [0.120, 0.070, 0.012], [0.085, 0.0, tray_z], [0.20, 0.22, 0.25], s_j)
        _box(sim, 'Gripper_Base', [0.036, 0.086, 0.014], [0.137, 0.0, tray_z], [0.25, 0.28, 0.32], tray)
        for rtag, sy in [('L', 0.026), ('R', -0.026)]:
            _box(sim, f'Puller_Slide_Rail_{rtag}', [0.250, 0.008, 0.008], [0.010, sy, tray_z - 0.008], [0.76, 0.78, 0.82], tray)
        _box(sim, 'Cam_Bracket', [0.014, 0.024, 0.042], [0.110, 0.0, tray_z + 0.021], [0.25, 0.28, 0.32], tray)
        _stl(sim, 'UVC_Webcam_Body', 'uvc_webcam.stl', [0.116, 0.0, tray_z + 0.044], [0, 0, 0],
             [0.08, 0.40, 0.82], tray, fallback_size=(0.028, 0.060, 0.022))

    palm = sim.createDummy(0.008)
    sim.setObjectAlias(palm, 'palm')
    sim.setObjectPosition(palm, -1, [0.200, 0.0, tray_z])
    sim.setObjectParent(palm, tray, True)
    _hide_helper(sim, palm)

    tip = sim.createDummy(0.008)
    sim.setObjectAlias(tip, 'tip')
    sim.setObjectPosition(tip, -1, [0.200, 0.0, tray_z])
    sim.setObjectParent(tip, tray, True)
    _hide_helper(sim, tip)

    # Parallel Gripper Fingers (kept for joint actuation compatibility)
    fl = _joint(sim, 'finger_l', sim.joint_prismatic_subtype,
                [0.175,  0.025, tray_z], [-math.pi/2, 0.0, 0.0], 0.0, 0.08, tray)
    fr = _joint(sim, 'finger_r', sim.joint_prismatic_subtype,
                [0.175, -0.025, tray_z], [ math.pi/2, 0.0, 0.0], 0.0, 0.08, tray)
    if cad_meta is None or 'Gripper_Assembly' not in cad_meta:
        _stl(sim, 'Finger_L', 'gripper_finger.stl', [0.175,  0.025, tray_z], [0.0, 0.0, 0.0],
             [0.80, 0.82, 0.85], fl, fallback_size=(0.065, 0.012, 0.030))
        _stl(sim, 'Finger_R', 'gripper_finger.stl', [0.175, -0.025, tray_z], [0.0, 0.0, math.pi],
             [0.80, 0.82, 0.85], fr, fallback_size=(0.065, 0.012, 0.030))

    # Live Vision Sensor (`gripper_cam` with visible FOV frustum)
    try:
        cam = sim.createVisionSensor(0, [640, 480, 0, 0], [0.04, 2.5, math.radians(60.0), 0.02, 0, 0, 0, 0, 0, 0, 0])
        sim.setObjectAlias(cam, 'gripper_cam')
        sim.setObjectPosition(cam, -1, [0.138, 0.0, tray_z + 0.044])
        sim.setObjectOrientation(cam, -1, [0.0, math.pi/2, 0.0])
        sim.setObjectParent(cam, tray, True)
        try:
            sim.setObjectInt32Param(cam, sim.visionintparam_pov_display_enabled, 1)
        except Exception:
            pass
    except Exception:
        pass

    return root


def build_books(sim):
    matrices = {}
    for code, pos in HOME_BOOK_CENTERS_M.items():
        col = BOOK_COLORS.get(code, [0.2, 0.5, 0.8])
        h = _box(sim, code, C.BOOK_SIZE, pos, col, parent=-1, static=True, respondable=False, mass=C.BOOK_MASS)

        spine_x = pos[0] - C.BOOK_SIZE[0] / 2.0
        _box(sim, f'{code}_QR_Bg', [0.002, 0.038, 0.042],
             [spine_x - 0.0012, pos[1], pos[2] + 0.015], [0.98, 0.98, 0.98],
             parent=h, static=True, respondable=False)
        _stl(sim, f'{code}_QR', f'qr_{code}.stl',
             [spine_x - 0.0025, pos[1], pos[2] + 0.015], [0.0, 0.0, 0.0],
             [0.04, 0.04, 0.04], parent=h, fallback_size=(0.0012, 0.034, 0.034))

        fallback_mat = [
            1.0, 0.0, 0.0, float(pos[0]),
            0.0, 1.0, 0.0, float(pos[1]),
            0.0, 0.0, 1.0, float(pos[2]),
        ]
        try:
            mat = list(sim.getObjectMatrix(h, -1))
            if len(mat) == 12 and abs(mat[3] - pos[0]) < 0.05 and abs(mat[7] - pos[1]) < 0.05:
                matrices[code] = {'center': list(pos), 'matrix': mat}
            else:
                matrices[code] = {'center': list(pos), 'matrix': fallback_mat}
        except Exception:
            matrices[code] = {'center': list(pos), 'matrix': fallback_mat}
    with open(BOOK_MATRICES_FILE, 'w', encoding='utf-8') as f:
        json.dump(matrices, f, indent=2)


def main():
    _ensure_assets()
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    parser = argparse.ArgumentParser(description='Build DUM-E v3.4 Z-Lift + Real CAD Meshes + 3D QR Books scene in CoppeliaSim.')
    parser.add_argument('--host', default='localhost')
    parser.add_argument('--port', type=int, default=23000)
    args = parser.parse_args()

    client = RemoteAPIClient(args.host, args.port)
    sim = client.require('sim')

    if sim.getSimulationState() != sim.simulation_stopped:
        sim.stopSimulation()
        time.sleep(0.5)

    print("[setup] Resetting CoppeliaSim scene...")
    try:
        sim.closeScene()
        time.sleep(0.2)
    except Exception:
        pass
    _clear_old_objects(sim)

    print("[setup] Building Corridor Track, Drop_Table, and Real 2'9\" x 3'0\" Almaris...")
    _box(sim, 'Corridor_Track', [4.4, 2.4, 0.004], [0.0, 0.0, 0.002], [0.22, 0.24, 0.28], -1)
    build_almari(sim, 'Cupboard_1', 1.65,  0.50)
    build_almari(sim, 'Cupboard_2', 1.65, -0.50)
    build_drop_table(sim)
    build_home_dock(sim)

    print("[setup] Importing 35x30cm Z-Lift LibBot CAD + 10 3D QR Books...")
    bot_root = build_zlift_robot(sim)
    sim.setObjectPosition(bot_root, -1, [C.HOME_DOCK_POS[0], C.HOME_DOCK_POS[1], 0.0])
    sim.setObjectOrientation(bot_root, -1, [0.0, 0.0, C.HOME_DOCK_POS[2]])
    build_books(sim)

    print("[setup] DUM-E v3.4 scene ready with Mecanum wheels, Gripper, Webcam, 3D QR spine meshes, and live gripper_cam!")


if __name__ == '__main__':
    main()
