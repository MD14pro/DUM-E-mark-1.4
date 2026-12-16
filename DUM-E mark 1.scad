// ============================================================================
// DUM-E (LibBot) Autonomous Library Station — High-Detail Parametric OpenSCAD
// ============================================================================
// Upgraded Features:
//   1. Symmetrical Mecanum Wheel Hubs & Hex Nuts (Fixed Left/Right Asymmetry):
//      - Left and Right wheels now properly mirror inner and outer features:
//        * Outer side (facing outward on BOTH sides): Symmetrical Stark Gold
//          wheel lock hex nuts + silver axle caps sitting cleanly on the outer hub plate.
//        * Inner side (facing chassis/motor on BOTH sides): Symmetrical brass hex
//          shaft couplers spanning inward to the DC planetary gearmotors.
//   2. CoppeliaSim Per-Link Zero-Origin STL Export Modes (for Perfect Physics):
//      - "coppelia_link0_base"       : Base chassis + RPi4 + Drivers + Motors (no wheels/arm)
//      - "coppelia_link1_turret"     : Yaw turret + shoulder clevis + servos (origin at Z_YAW)
//      - "coppelia_link2_L1"         : L1 Upper Arm (200mm) + DUM-E & Bicchu GANG badges (origin at Shoulder Pitch)
//      - "coppelia_link3_L2"         : L2 Forearm (180mm) + wrist servo (origin at Elbow Pitch)
//      - "coppelia_link4_wrist_palm" : Wrist bracket + guide rail + top ESP32-CAM (origin at Wrist Pitch)
//      - "coppelia_link5_finger_L"   : Left parallel dynamic finger (origin at rail slide)
//      - "coppelia_link6_finger_R"   : Right parallel dynamic finger (origin at rail slide)
//   3. Arm Dual-Side Badging (L1 Upper Arm Boom):
//      - Right Side (-Y outer face): Bold 3D "DUM-E" lettering.
//      - Left Side (+Y outer face, opposite to DUM-E): High-relief 3D badge
//        featuring "built by" + [Techy 3D Scorpion/Bicchu Logo] + "GANG".
//   4. Removed Front Grey Obstacle Slab, 20-Foot Distant Drop Table with Desktop PC,
//      Dual Pickup/Drop Cupboards, Top-Mounted ESP32-CAM, and Movable Kinematics.
// ============================================================================

/* [View & CoppeliaSim Export Selection] */
// Select "full_scene" for preview, or "coppelia_link*" to export individual moving links for CoppeliaSim
render_mode = "full_scene"; // ["full_scene", "robot_only", "arm_only", "bicchu_badge_only", "base_only", "mecanum_wheel_only", "gripper_esp32_only", "rpi4_only", "book_sample_only", "environment_only", "coppelia_link0_base", "coppelia_link1_turret", "coppelia_link2_L1", "coppelia_link3_L2", "coppelia_link4_wrist_palm", "coppelia_link5_finger_L", "coppelia_link6_finger_R"]

// Show ESP32-CAM optical FOV frustum cone from top of gripper
show_camera_fov = false;

// Show captured book held in DUM-E's parallel gripper
show_held_book = true;

// Open Acrylic Deck Cover (transparent/open to view Raspberry Pi 4 & wiring clearly)
show_electronics_clearly = true;

// Curve smoothness (36-48 for fast preview, 64-96 for high-res STL export)
$fn = 44;

/* [Movable Robot Joints & Animation Controls] */
// Enable automatic physics animation using OpenSCAD's View -> Animate ($t from 0 to 1)
enable_animation = false;

// Enable Inverse Kinematics (Law of Cosines) instead of manual joint sliders
use_inverse_kinematics = false;

// Manual Joint 1: Base Yaw Servo Angle (deg)
arm_yaw_deg = 20;          // [-170:1:170]
// Manual Joint 2: Shoulder Pitch Servo Angle from vertical (deg)
shoulder_pitch_deg = 28;   // [-75:1:105]
// Manual Joint 3: Elbow Pitch Servo Angle (deg)
elbow_pitch_deg = 48;      // [-125:1:125]
// Manual Joint 4: Wrist Pitch Servo Angle (deg)
wrist_pitch_deg = -16;     // [-100:1:100]
// Parallel Gripper Jaw Opening (mm) — slides fingers & rotates pinion gear
gripper_opening_mm = 36;   // [0:1:76]

/* [Holonomic Mecanum Drive Physics (vx, vy, wz)] */
// Forward velocity vx (mm/s) -> drives wheel rotation angles via Mecanum equations
drive_vx = 0;              // [-500:10:500]
// Strafe velocity vy (mm/s)
drive_vy = 0;              // [-500:10:500]
// Angular velocity wz (rad/s * 100)
drive_wz = 0;              // [-300:10:300]
// Elapsed physics time step (s) for manual wheel rotation preview
physics_time_s = 1.0;      // [0:0.1:10]
// Manual individual roller spin angle (deg)
roller_spin_deg = 0;       // [0:5:360]

/* [Inverse Kinematics Target (when use_inverse_kinematics = true)] */
ik_target_x = 250;         // [100:5:370]
ik_target_y = 60;          // [-250:5:250]
ik_target_z = 55;          // [-80:5:320]
ik_gripper_pitch_deg = 0;  // [-60:1:60]

/* [Robot Global Position & 20-Foot Table Distance (mm / deg)] */
robot_pos_x = 0;           // [-6000:50:500]
robot_pos_y = 0;           // [-500:10:500]
robot_heading_deg = 0;     // [-180:1:180]

// Drop Table distance: 20 feet = 20 * 304.8 mm = 6096 mm
drop_table_x = -6096;      // [-7500:50:-1000]
drop_table_y = 0;          // [-1000:20:1000]

/* [Core Physical Dimensions (Synced with config.py)] */
base_length = 300;         // 30 cm footprint length (BODY_SIZE[0] = 0.30 m)
base_width  = 300;         // 30 cm footprint width
base_height = 76;          // Chassis height (Z_YAW ~ 0.095 m)
ground_clearance = 18;     // Bottom clearance
wheel_diameter = 80;       // 80 mm diameter Mecanum wheel (WHEEL_DIAMETER = 0.080 m)
wheel_width = 40;          // Axial width of Mecanum wheel
wheel_track_offset = 26;   // Offset of wheel center from chassis side

L1_shoulder_to_elbow = 200; // ARM_L1 = 0.20 m (200 mm)
L2_elbow_to_wrist    = 180; // ARM_L2 = 0.18 m (180 mm)
L3_wrist_to_tip      = 120; // ARM_L3 = 0.12 m (120 mm to gripper tip)


// ============================================================================
// 1. PHYSICS & KINEMATICS ENGINE (Mecanum + 4-DOF Arm IK + Joint Limits)
// ============================================================================
function clamp_val(v, lo, hi) = min(max(v, lo), hi);

function s_curve(t) = let(c = clamp_val(t, 0, 1)) c * c * (3 - 2 * c);

function solve_arm_ik(x, y, z, phi_deg) =
    let(
        yaw_raw = atan2(y, x),
        yaw = clamp_val(yaw_raw, -170, 170),
        r_total = sqrt(x*x + y*y),
        r_wrist = r_total - L3_wrist_to_tip * cos(phi_deg),
        z_wrist = z + L3_wrist_to_tip * sin(phi_deg),
        d_raw = sqrt(r_wrist*r_wrist + z_wrist*z_wrist),
        d = clamp_val(d_raw, 45, L1_shoulder_to_elbow + L2_elbow_to_wrist - 1),
        d_sq = d * d,
        cos_theta2 = clamp_val(
            (d_sq - L1_shoulder_to_elbow*L1_shoulder_to_elbow - L2_elbow_to_wrist*L2_elbow_to_wrist) /
            (2 * L1_shoulder_to_elbow * L2_elbow_to_wrist), -1, 1
        ),
        theta2 = clamp_val(acos(cos_theta2), -125, 125),
        alpha = atan2(r_wrist, z_wrist),
        beta_cos = clamp_val(
            (L1_shoulder_to_elbow*L1_shoulder_to_elbow + d_sq - L2_elbow_to_wrist*L2_elbow_to_wrist) /
            (2 * L1_shoulder_to_elbow * d), -1, 1
        ),
        beta = acos(beta_cos),
        theta1 = clamp_val(alpha - beta, -75, 105),
        theta3 = clamp_val((90 + phi_deg) - (theta1 + theta2), -100, 100)
    )
    [yaw, theta1, theta2, theta3];

R_wheel = wheel_diameter / 2; // 40 mm
k_geom  = (base_length * 0.66)/2 + (base_width/2 + wheel_track_offset);
wz_rad  = drive_wz / 100.0;

anim_phase = enable_animation ? s_curve(abs(2 * $t - 1)) : 0;

eff_robot_x = enable_animation ? (200 - 5800 * anim_phase) : robot_pos_x;
eff_robot_y = enable_animation ? (160 * sin($t * 360)) : robot_pos_y;
eff_heading = enable_animation ? (180 * anim_phase) : robot_heading_deg;

ik_angles = solve_arm_ik(ik_target_x, ik_target_y, ik_target_z, ik_gripper_pitch_deg);

active_yaw = enable_animation ? (45 * sin($t * 360)) :
             (use_inverse_kinematics ? ik_angles[0] : clamp_val(arm_yaw_deg, -170, 170));
active_shoulder = enable_animation ? (15 + 30 * anim_phase) :
                  (use_inverse_kinematics ? ik_angles[1] : clamp_val(shoulder_pitch_deg, -75, 105));
active_elbow = enable_animation ? (65 - 35 * anim_phase) :
               (use_inverse_kinematics ? ik_angles[2] : clamp_val(elbow_pitch_deg, -125, 125));
active_wrist = enable_animation ? ((90) - (active_shoulder + active_elbow)) :
               (use_inverse_kinematics ? ik_angles[3] : clamp_val(wrist_pitch_deg, -100, 100));
active_jaw = enable_animation ? (34 + 18 * sin($t * 720)) : clamp_val(gripper_opening_mm, 0, 76);

rad_to_deg = 180 / PI;
fl_omega_deg = ((drive_vx - drive_vy - k_geom * wz_rad) / R_wheel) * rad_to_deg * physics_time_s + (enable_animation ? $t * 2880 : 0);
fr_omega_deg = ((drive_vx + drive_vy + k_geom * wz_rad) / R_wheel) * rad_to_deg * physics_time_s + (enable_animation ? $t * 2880 : 0);
rl_omega_deg = ((drive_vx + drive_vy - k_geom * wz_rad) / R_wheel) * rad_to_deg * physics_time_s + (enable_animation ? $t * 2880 : 0);
rr_omega_deg = ((drive_vx - drive_vy + k_geom * wz_rad) / R_wheel) * rad_to_deg * physics_time_s + (enable_animation ? $t * 2880 : 0);


// ============================================================================
// 2. COLOR PALETTE
// ============================================================================
c_dark_metal   = [0.16, 0.18, 0.20];
c_gunmetal     = [0.28, 0.31, 0.35];
c_kuka_orange  = [0.96, 0.42, 0.06];
c_stark_gold   = [0.92, 0.74, 0.20];
c_alu_silver   = [0.80, 0.82, 0.85];
c_wheel_rubber = [0.12, 0.12, 0.14];
c_pcb_green    = [0.06, 0.48, 0.22];
c_pcb_black    = [0.10, 0.11, 0.13];
c_pcb_blue     = [0.08, 0.28, 0.65];
c_servo_body   = [0.14, 0.15, 0.18];
c_servo_horn   = [0.75, 0.12, 0.15];
c_copper       = [0.82, 0.52, 0.22];
c_shelf_wood   = [0.56, 0.38, 0.22];
c_table_wood   = [0.82, 0.77, 0.70];
c_screen_glow  = [0.08, 0.68, 0.92];


// ============================================================================
// 3. TECHY SCORPION (BICCHU) LOGO & ARM SIDE SIGNATURE BADGE
// ============================================================================
module techy_scorpion_2d() {
    for (seg = [-2.2, 0, 2.2])
        translate([seg, -1.0])
            circle(r = 1.95 - abs(seg)*0.20, $fn = 6);

    for (sy = [-1, 1]) {
        hull() {
            translate([-2.4, sy * 1.2 - 1.0]) circle(r = 0.60, $fn = 6);
            translate([-5.2, sy * 3.1 - 1.0]) circle(r = 0.65, $fn = 6);
        }
        hull() {
            translate([-5.2, sy * 3.1 - 1.0]) circle(r = 0.70, $fn = 6);
            translate([-7.7, sy * 4.1 - 1.0]) circle(r = 0.35, $fn = 6);
        }
        hull() {
            translate([-5.2, sy * 3.1 - 1.0]) circle(r = 0.60, $fn = 6);
            translate([-7.3, sy * 2.0 - 1.0]) circle(r = 0.32, $fn = 6);
        }
    }

    for (leg_i = [0 : 3]) {
        lx = -1.6 + leg_i * 1.35;
        hull() {
            translate([lx, -2.0]) circle(r = 0.42, $fn = 6);
            translate([lx - 0.6 + leg_i*0.3, -4.5]) circle(r = 0.36, $fn = 6);
        }
        hull() {
            translate([lx - 0.6 + leg_i*0.3, -4.5]) circle(r = 0.36, $fn = 6);
            translate([lx - 1.4 + leg_i*0.4, -6.2]) circle(r = 0.24, $fn = 6);
        }
        hull() {
            translate([lx, 0.2]) circle(r = 0.42, $fn = 6);
            translate([lx + 0.5, 2.5]) circle(r = 0.34, $fn = 6);
        }
    }

    tail_pts = [
        [3.2, -0.8],
        [5.1,  0.2],
        [6.1,  2.1],
        [5.5,  4.2],
        [3.6,  5.4],
        [1.3,  5.6]
    ];
    for (t_i = [0 : 4]) {
        hull() {
            translate(tail_pts[t_i])     circle(r = 0.68 - t_i*0.04, $fn = 6);
            translate(tail_pts[t_i + 1]) circle(r = 0.62 - t_i*0.04, $fn = 6);
        }
    }
    translate([1.3, 5.6]) circle(r = 0.92, $fn = 6);
    polygon(points = [[1.3, 6.4], [1.3, 4.8], [-1.6, 5.3]]);
}

module arm_bicchu_gang_badge() {
    badge_len = 156;
    badge_h   = 28;

    color(c_dark_metal)
    linear_extrude(height = 1.8)
        offset(r = 4)
            square([badge_len - 8, badge_h - 8], center = true);

    color(c_screen_glow)
    translate([0, 0, 1.4])
        linear_extrude(height = 1.0)
            difference() {
                offset(r = 4) square([badge_len - 8, badge_h - 8], center = true);
                offset(r = 2.5) square([badge_len - 12, badge_h - 12], center = true);
            }

    color([0.96, 0.97, 0.99])
    translate([-46, 0, 1.8])
        linear_extrude(height = 2.4)
            text("built by", size = 8.8, font = "Liberation Sans:style=Bold", halign = "center", valign = "center");

    color(c_stark_gold)
    translate([3, 0, 1.8])
        linear_extrude(height = 2.8)
            scale([1.65, 1.65, 1])
                techy_scorpion_2d();

    color(c_screen_glow)
    translate([3, -1.65, 4.6])
        cylinder(h = 0.8, r = 1.5, $fn = 6);

    color(c_stark_gold)
    translate([48, 0, 1.8])
        linear_extrude(height = 2.6)
            text("GANG", size = 11.5, font = "Liberation Sans:style=Bold", halign = "center", valign = "center");
}


// ============================================================================
// 4. HIGH-DETAIL MECANUM WHEEL + DC GEARMOTOR & ENCODER (80mm Dia)
// ============================================================================
// Symmetrical Hubs: is_left determines inward (chassis) vs outward (exposed) sides
// so that brass motor couplers always point towards the chassis, and outer hex nuts
// always sit flush on the outside on both left and right wheels!
module detailed_mecanum_roller(roller_len = 31, r_mid = 6.3, r_end = 4.1) {
    rotate([0, 0, roller_spin_deg]) {
        color(c_alu_silver)
        cylinder(h = roller_len + 5, r = 1.4, center = true);

        color(c_wheel_rubber) {
            cylinder(h = roller_len * 0.34, r = r_mid, center = true);
            for (z_sign = [-1, 1]) {
                translate([0, 0, z_sign * (roller_len * 0.19)])
                    cylinder(
                        h  = roller_len * 0.28,
                        r1 = (z_sign > 0) ? r_mid * 0.97 : r_end,
                        r2 = (z_sign > 0) ? r_end : r_mid * 0.97,
                        center = true
                    );
            }
        }
    }
}

module mecanum_wheel_detailed(chirality = 1, wheel_rot_deg = 0, is_left = true) {
    r_wheel = wheel_diameter / 2; // 40 mm
    num_rollers = 12;
    roller_pitch_r = r_wheel - 5.8;

    // Local wheel Z rotates into world -Y.
    // Left wheels (+Y): Inward towards chassis is +Z, Outward is -Z.
    // Right wheels (-Y): Inward towards chassis is -Z, Outward is +Z.
    inward_z  = is_left ?  1 : -1;
    outward_z = is_left ? -1 :  1;

    rotate([90, 0, 0])
    rotate([0, 0, wheel_rot_deg]) {
        // 1. Central Aluminum Hub & 6 Structural Spokes
        color(c_stark_gold)
        difference() {
            union() {
                cylinder(h = wheel_width * 0.55, r = 14, center = true);
                for (i = [0 : 5])
                    rotate([0, 0, i * 60])
                        cube([r_wheel * 1.45, 5.5, wheel_width * 0.42], center = true);
                cylinder(h = wheel_width * 0.45, r = r_wheel - 10.5, center = true);
            }
            cylinder(h = wheel_width + 4, r = 4, center = true);
            for (i = [0 : 5])
                rotate([0, 0, i * 60 + 30])
                    translate([9.5, 0, 0])
                        cylinder(h = wheel_width + 4, r = 1.6, center = true);
        }

        // 2. Twin Laser-Cut Outer Side Plates with 12 Angled Roller Fork Lugs
        color(c_dark_metal)
        for (side = [-1, 1]) {
            translate([0, 0, side * (wheel_width/2 - 2.2)])
                difference() {
                    cylinder(h = 2.4, r = r_wheel - 6.8, center = true);
                    cylinder(h = 6, r = 14.2, center = true);
                    for (i = [0 : 5])
                        rotate([0, 0, i * 60 + 30])
                            translate([21, 0, 0])
                                cylinder(h = 6, r = 4.2, center = true);
                }
        }

        // 3. 12 Angled Fork Brackets + Crowned Barrel Rollers at +/- 45 deg
        for (i = [0 : num_rollers - 1]) {
            rotate([0, 0, i * (360 / num_rollers)])
                translate([roller_pitch_r, 0, 0])
                    rotate([chirality * 45, 0, 0]) {
                        color(c_gunmetal)
                        for (end_s = [-1, 1])
                            translate([-2.5, 0, end_s * 16.2])
                                cube([6, 4.5, 1.8], center = true);

                        detailed_mecanum_roller(roller_len = 30.5, r_mid = 6.2, r_end = 4.0);
                    }
        }

        // 4. Brass Hex Shaft Coupler (Facing INWARD towards chassis/motor on BOTH sides)
        color(c_copper)
        translate([0, 0, inward_z * (wheel_width/2 + 5)])
            cylinder(h = 10, r = 7, $fn = 6, center = true);

        // 5. Outer Wheel Axle Lock Nut & Hub Cap (Facing OUTWARD on BOTH sides)
        color(c_stark_gold)
        translate([0, 0, outward_z * (wheel_width/2 + 1.8)]) {
            cylinder(h = 3.6, r = 6.5, $fn = 6, center = true);
            color(c_alu_silver)
            translate([0, 0, outward_z * 2.0])
                cylinder(h = 1.6, r = 3, center = true);
        }
    }
}

module dc_gearmotor_with_encoder() {
    color(c_alu_silver)
    cylinder(h = 26, r = 12.5);
    color(c_dark_metal)
    translate([0, 0, 26])
        cylinder(h = 32, r = 12);
    color(c_pcb_blue)
    translate([0, 0, 58])
        cylinder(h = 3, r = 11.5);
    color(c_dark_metal)
    translate([0, 0, 61])
        cylinder(h = 6, r = 9);
    color(c_gunmetal) {
        translate([0, 0, 1.5])
            cylinder(h = 3, r = 15);
        translate([12, -14, 0])
            cube([3, 28, 28]);
    }
}


// ============================================================================
// 5. ELECTRONIC COMPONENTS SUITE (RPi 4, Servo Motors, Drivers, ESP32-CAM)
// ============================================================================
module raspberry_pi_4() {
    pcb_l = 85;
    pcb_w = 56;
    pcb_t = 1.8;

    color(c_copper)
    for (x_p = [-pcb_l/2 + 3.5, pcb_l/2 - 23.5], y_p = [-pcb_w/2 + 3.5, pcb_w/2 - 3.5])
        translate([x_p, y_p, -6])
            cylinder(h = 6, r = 2.5, $fn = 6);

    color(c_pcb_green)
    translate([0, 0, pcb_t/2])
        cube([pcb_l, pcb_w, pcb_t], center = true);

    color(c_dark_metal)
    translate([-8, pcb_w/2 - 3.5, pcb_t + 4.2])
        cube([51, 5, 8.5], center = true);
    color(c_stark_gold)
    for (p = [-24 : 2.54 : 24])
        translate([-8 + p, pcb_w/2 - 3.5, pcb_t + 8.5])
            cube([0.8, 3.2, 3], center = true);

    color(c_dark_metal)
    translate([-12, -2, pcb_t + 1])
        cube([15, 15, 2], center = true);
    color(c_alu_silver)
    translate([-12, -2, pcb_t + 4.5])
        difference() {
            cube([18, 18, 5], center = true);
            for (slot = [-6 : 3 : 6])
                translate([0, slot, 1.5])
                    cube([20, 1.2, 4], center = true);
        }

    color(c_dark_metal)
    translate([6, -2, pcb_t + 1])
        cube([12, 10, 1.8], center = true);
    color(c_alu_silver)
    translate([-28, 12, pcb_t + 1.2])
        cube([11, 13, 2.2], center = true);

    color(c_alu_silver)
    translate([pcb_l/2 - 8, 17.5, pcb_t + 6.8])
        cube([21, 16, 13.5], center = true);

    color(c_alu_silver)
    translate([pcb_l/2 - 7, 0.5, pcb_t + 7.5])
        cube([17.5, 13.5, 15], center = true);
    color([0.1, 0.45, 0.95])
    translate([pcb_l/2 + 1, 0.5, pcb_t + 7.5])
        cube([2, 11, 12], center = true);

    color(c_alu_silver)
    translate([pcb_l/2 - 7, -17, pcb_t + 7.5])
        cube([17.5, 13.5, 15], center = true);
    color(c_dark_metal)
    translate([pcb_l/2 + 1, -17, pcb_t + 7.5])
        cube([2, 11, 12], center = true);

    color(c_alu_silver) {
        translate([-pcb_l/2 + 11, -pcb_w/2 + 3.5, pcb_t + 1.6]) cube([9, 7.5, 3.2], center = true);
        translate([-pcb_l/2 + 25, -pcb_w/2 + 3.5, pcb_t + 1.6]) cube([6.5, 7.5, 3.2], center = true);
        translate([-pcb_l/2 + 38, -pcb_w/2 + 3.5, pcb_t + 1.6]) cube([6.5, 7.5, 3.2], center = true);
    }
    color(c_dark_metal)
    translate([-pcb_l/2 + 54, -pcb_w/2 + 6, pcb_t + 3])
        cube([7, 12, 6], center = true);

    color([0.92, 0.90, 0.85]) {
        translate([2, -12, pcb_t + 2.5]) cube([2.5, 22, 5], center = true);
        translate([-36, -2, pcb_t + 2.5]) cube([2.5, 22, 5], center = true);
    }
}

module servo_and_motor_drivers() {
    translate([0, 0, 0]) {
        color(c_pcb_blue)
        cube([62, 25, 1.8], center = true);
        color([0.9, 0.8, 0.1])
        translate([0, 4, 4]) cube([50, 2.5, 6], center = true);
        color([0.85, 0.15, 0.15])
        translate([0, 1.5, 4]) cube([50, 2.5, 6], center = true);
        color(c_dark_metal)
        translate([0, -1, 4]) cube([50, 2.5, 6], center = true);
        color([0.1, 0.7, 0.25])
        translate([0, -8, 5]) cube([10, 8, 9], center = true);
        color(c_dark_metal)
        translate([-22, -7, 5]) cylinder(h = 9, r = 3.5, center = true);
    }

    translate([0, -38, 0]) {
        color([0.78, 0.12, 0.12])
        cube([44, 44, 1.8], center = true);
        color(c_dark_metal)
        translate([0, 0, 8])
            cube([24, 16, 14], center = true);
        color([0.1, 0.4, 0.85]) {
            translate([-17, 0, 5]) cube([8, 22, 9], center = true);
            translate([ 17, 0, 5]) cube([8, 22, 9], center = true);
        }
    }
}

module high_torque_servo(horn_angle_deg = 0, show_horn = true) {
    color(c_servo_body) {
        translate([0, 0, -19])
            cube([40, 20, 36], center = true);
        translate([0, 0, -10])
            cube([54, 20, 2.8], center = true);
        translate([10, 0, -1])
            cylinder(h = 4, r = 9.5);
    }
    color(c_servo_horn)
    translate([0, 0, -19])
        cube([40.4, 20.4, 14], center = true);

    color(c_copper)
    translate([10, 0, 2])
        cylinder(h = 4, r = 3);

    if (show_horn) {
        translate([10, 0, 5])
            rotate([0, 0, horn_angle_deg]) {
                color(c_servo_horn) {
                    cylinder(h = 3, r = 7.5);
                    hull() {
                        cylinder(h = 2.5, r = 6);
                        translate([24, 0, 0]) cylinder(h = 2.5, r = 4);
                    }
                }
            }
    }
}

module esp32_cam_module() {
    color(c_kuka_orange) {
        difference() {
            translate([0, 0, -2])
                cube([32, 45, 7], center = true);
            translate([0, 0, 0])
                cube([28, 41, 6], center = true);
        }
        for (sy = [-16, 16])
            translate([-18, sy, -2])
                cube([10, 6, 7], center = true);
    }

    color(c_pcb_black)
    cube([27, 40.5, 1.6], center = true);

    color(c_dark_metal)
    for (sx = [-11.5, 11.5])
        translate([sx, 0, -2.5])
            cube([2.5, 38, 4], center = true);

    color(c_alu_silver)
    translate([0, -9, 2.2])
        cube([16, 18, 2.8], center = true);

    color(c_alu_silver)
    translate([0, 11, -2.2])
        cube([15, 14, 2.4], center = true);

    color([1.0, 0.98, 0.80])
    translate([9, 8, 1.5])
        cube([3.5, 3.5, 1.4], center = true);

    color([0.85, 0.55, 0.15])
    translate([0, 4, 2.0])
        cube([8, 14, 0.8], center = true);
    color(c_dark_metal)
    translate([0, 10, 4.5])
        cube([8.5, 8.5, 5], center = true);
    color(c_dark_metal)
    translate([0, 10, 7])
        cylinder(h = 4.5, r = 4.2);
    color(c_screen_glow)
    translate([0, 10, 11.2])
        cylinder(h = 0.8, r = 3.2);
}


// ============================================================================
// 6. ROBOT BASE CHASSIS WITH "DUM-E" BADGING & ELECTRONICS BAY
// ============================================================================
module robot_base_shell_no_wheels() {
    wheel_z = wheel_diameter / 2;
    wheelbase_x = base_length * 0.66;

    // 1. Four Planetary DC Gearmotors with Encoders Inside Chassis Corners
    for (sx = [-1, 1], sy = [-1, 1]) {
        translate([sx * wheelbase_x/2, sy * (base_width/2 + 2), wheel_z])
            rotate([sy > 0 ? 90 : -90, 0, 0])
                dc_gearmotor_with_encoder();
    }

    // 2. Lower Structural Chassis Frame (300 x 300 mm footprint)
    color(c_dark_metal)
    translate([0, 0, ground_clearance])
        linear_extrude(height = 16)
            offset(r = 14)
                square([base_length - 28, base_width - 28], center = true);

    // Internal 15.0 kg Counterweight Ballast + 3S LiPo Battery Pack
    color([0.12, 0.42, 0.82])
    translate([-75, 48, ground_clearance + 16])
        cube([105, 65, 36], center = true);
    color([0.95, 0.75, 0.08])
    translate([-20, 48, ground_clearance + 26])
        cube([14, 16, 9], center = true);

    // 3. KUKA Orange Side Armor Shells
    color(c_kuka_orange)
    translate([0, 0, ground_clearance + 14])
        difference() {
            linear_extrude(height = base_height - 28)
                offset(r = 16)
                    square([base_length - 24, base_width - 24], center = true);
            translate([0, 0, -2])
                linear_extrude(height = base_height)
                    offset(r = 12)
                        square([base_length - 36, base_width - 36], center = true);
            for (sx = [-1, 1], sy = [-1, 1])
                translate([sx * wheelbase_x/2, sy * (base_width/2 + 4), 18])
                    cube([wheel_diameter + 14, 34, base_height], center = true);
        }

    // 4. Embossed "DUM-E" Nameplates on Left (+Y), Right (-Y), and Front (+X) Armor
    color(c_stark_gold) {
        translate([0, -base_width/2 + 11, ground_clearance + 36])
            rotate([90, 0, 0])
                linear_extrude(height = 3.5)
                    text("DUM-E", size = 22, font = "Liberation Sans:style=Bold", halign = "center", valign = "center");

        translate([0, base_width/2 - 11, ground_clearance + 36])
            rotate([90, 0, 180])
                linear_extrude(height = 3.5)
                    text("DUM-E", size = 22, font = "Liberation Sans:style=Bold", halign = "center", valign = "center");

        translate([base_length/2 - 11, 0, ground_clearance + 36])
            rotate([90, 0, 90])
                linear_extrude(height = 3.5)
                    text("DUM-E", size = 18, font = "Liberation Sans:style=Bold", halign = "center", valign = "center");
    }

    // 5. Top Aluminum Mounting Deck
    deck_z = ground_clearance + base_height - 12;
    color(c_alu_silver)
    translate([0, 0, deck_z])
        difference() {
            linear_extrude(height = 12)
                offset(r = 14)
                    square([base_length - 28, base_width - 28], center = true);
            translate([-75, 0, -2])
                cube([110, 210, 18], center = true);
        }

    // 6. Onboard Electronics Mounted on Rear/Side Deck
    translate([-75, -52, deck_z + 18])
        rotate([0, 0, 90])
            raspberry_pi_4();

    translate([-10, -85, deck_z + 14])
        servo_and_motor_drivers();

    if (!show_electronics_clearly) {
        color([0.85, 0.92, 0.98, 0.35])
        translate([-75, 0, deck_z + 38])
            cube([115, 220, 3], center = true);
    }

    // Front Scanning LiDAR Sensor Puck
    color(c_dark_metal)
    translate([base_length/2 - 28, 0, deck_z + 12])
        cylinder(h = 20, r = 22);
    color(c_screen_glow)
    translate([base_length/2 - 28, 0, deck_z + 20])
        cylinder(h = 8, r = 22.5);
}

module robot_base() {
    wheel_z = wheel_diameter / 2;
    wheelbase_x = base_length * 0.66;
    track_y = base_width + 2 * wheel_track_offset;

    // 1. Symmetrical Mecanum Wheels: Left wheels have is_left=true, Right wheels have is_left=false
    // This ensures outer hex nuts are on the outside on BOTH sides, and brass motor couplers face the chassis on BOTH sides!
    translate([ wheelbase_x/2,  track_y/2, wheel_z])
        mecanum_wheel_detailed(chirality =  1, wheel_rot_deg = fl_omega_deg, is_left = true);
    translate([ wheelbase_x/2, -track_y/2, wheel_z])
        mecanum_wheel_detailed(chirality = -1, wheel_rot_deg = fr_omega_deg, is_left = false);
    translate([-wheelbase_x/2,  track_y/2, wheel_z])
        mecanum_wheel_detailed(chirality = -1, wheel_rot_deg = rl_omega_deg, is_left = true);
    translate([-wheelbase_x/2, -track_y/2, wheel_z])
        mecanum_wheel_detailed(chirality =  1, wheel_rot_deg = rr_omega_deg, is_left = false);

    robot_base_shell_no_wheels();
}


// ============================================================================
// 7. MODULAR ARM & GRIPPER LINKS (FOR BOTH FULL SCENE & COPPELIASIM EXPORT)
// ============================================================================
// Link 1: Yaw Turret (Origin at Base Deck Z_YAW)
module link1_yaw_turret(shoulder_deg = 0) {
    turret_height = 54;
    color(c_dark_metal)
    cylinder(h = 18, r = 50);

    color(c_kuka_orange)
    for (sy = [-1, 1]) {
        translate([0, sy * 30, 18])
            hull() {
                cylinder(h = 4, r = 22);
                translate([0, 0, turret_height - 18])
                    rotate([90, 0, 0])
                        cylinder(h = 12, r = 22, center = true);
            }
    }

    translate([0, 0, turret_height]) {
        translate([0, 42, -10])
            rotate([90, 0, 180])
                high_torque_servo(horn_angle_deg = shoulder_deg, show_horn = true);
        translate([0, -42, -10])
            rotate([-90, 0, 0])
                high_torque_servo(horn_angle_deg = -shoulder_deg, show_horn = true);

        color(c_alu_silver)
        rotate([90, 0, 0])
            cylinder(h = 78, r = 10, center = true);
    }
}

// Link 2: Upper Arm Boom L1 = 200mm with DUM-E (-Y) & Bicchu GANG (+Y) Badges (Origin at Shoulder Pitch)
module link2_upper_arm_L1(elbow_deg = 0) {
    color(c_kuka_orange)
    for (sy = [-1, 1]) {
        translate([0, sy * 19, 0])
            hull() {
                rotate([90, 0, 0]) cylinder(h = 10, r = 20, center = true);
                translate([0, 0, L1_shoulder_to_elbow])
                    rotate([90, 0, 0]) cylinder(h = 10, r = 17, center = true);
            }
    }

    // SIDE 1 (-Y outer face): "DUM-E"
    color(c_stark_gold)
    translate([0, -24, L1_shoulder_to_elbow / 2])
        rotate([90, -90, 0])
            linear_extrude(height = 3.0)
                text("DUM-E", size = 16, font = "Liberation Sans:style=Bold", halign = "center", valign = "center");

    // SIDE 2 (+Y outer face): "built by [Techy Scorpion Logo] GANG"
    translate([0, 24, L1_shoulder_to_elbow / 2])
        rotate([-90, -90, 0])
            arm_bicchu_gang_badge();

    color(c_dark_metal)
    for (z_pos = [55, 140])
        translate([0, 0, z_pos])
            cube([24, 36, 14], center = true);

    translate([0, 0, L1_shoulder_to_elbow]) {
        translate([-10, -34, 0])
            rotate([-90, 0, 0])
                high_torque_servo(horn_angle_deg = elbow_deg, show_horn = true);
        color(c_dark_metal)
        rotate([90, 0, 0])
            cylinder(h = 58, r = 10, center = true);
    }
}

// Link 3: Forearm L2 = 180mm (Origin at Elbow Pitch)
module link3_forearm_L2(wrist_deg = 0) {
    color(c_alu_silver)
    hull() {
        rotate([90, 0, 0]) cylinder(h = 24, r = 16, center = true);
        translate([0, 0, L2_elbow_to_wrist])
            rotate([90, 0, 0]) cylinder(h = 22, r = 14, center = true);
    }

    color(c_kuka_orange)
    translate([0, 0, L2_elbow_to_wrist / 2])
        cube([34, 26, L2_elbow_to_wrist * 0.62], center = true);

    translate([0, 0, L2_elbow_to_wrist]) {
        translate([-10, -28, 0])
            rotate([-90, 0, 0])
                high_torque_servo(horn_angle_deg = wrist_deg, show_horn = true);
    }
}

// Link 4: Wrist Palm + Guide Rail + Top-Mounted ESP32-CAM (Origin at Wrist Pitch)
module link4_wrist_palm_esp32(jaw_open = 36) {
    palm_base_len = 45;
    rail_thick    = 13;
    pinion_angle  = (jaw_open / 76.0) * 180;

    color(c_dark_metal) {
        rotate([0, 90, 0])
            cylinder(h = 46, r = 16, center = true);
        translate([0, 0, palm_base_len/2])
            cube([38, 36, palm_base_len], center = true);
    }

    color(c_alu_silver)
    translate([0, 0, palm_base_len + rail_thick/2])
        cube([42, 118, rail_thick], center = true);
    color(c_dark_metal)
    for (x_off = [-12, 12])
        translate([x_off, 0, palm_base_len + rail_thick + 3])
            rotate([90, 0, 0])
                cylinder(h = 114, r = 3, center = true);

    translate([18, 0, palm_base_len - 10]) {
        color(c_servo_body)
        cube([12, 23, 24], center = true);
        color(c_servo_horn)
        translate([0, 0, 14])
            rotate([0, 0, pinion_angle])
                cylinder(h = 4, r = 8, $fn = 16);
    }

    // Top-Mounted ESP32-CAM on Gripper Housing
    color(c_dark_metal)
    translate([-28, 0, palm_base_len + rail_thick/2])
        cube([18, 42, rail_thick], center = true);

    translate([-44, 0, palm_base_len + rail_thick/2 + 6])
        rotate([0, 0, 90])
            esp32_cam_module();

    if (show_camera_fov) {
        color([0.15, 0.78, 1.0, 0.22])
        translate([-54, 0, palm_base_len + rail_thick + 14])
            hull() {
                cube([4, 4, 1], center = true);
                translate([0, 0, 165])
                    cube([120, 160, 1], center = true);
            }
    }
}

// Link 5 & 6: Individual Parallel Gripper Finger (side = +1 for Left/+Y, -1 for Right/-Y)
module link_gripper_finger(side = 1, half_gap = 18) {
    palm_base_len = 45;
    rail_thick    = 13;
    finger_len    = L3_wrist_to_tip - palm_base_len - rail_thick; // 62 mm

    color(c_dark_metal)
    translate([0, 0, finger_len/2])
        cube([28, 12, finger_len], center = true);

    color(c_alu_silver)
    translate([14, -side * (half_gap/2), -4])
        cube([5, half_gap + 10, 4], center = true);

    color(c_kuka_orange)
    translate([0, -side * 5.5, finger_len * 0.56])
        cube([24, 3.2, finger_len * 0.78], center = true);
}

module gripper_with_esp32_cam(jaw_open = 36, held_book = true) {
    palm_base_len = 45;
    rail_thick    = 13;
    half_gap      = clamp_val(jaw_open, 0, 76) / 2;

    link4_wrist_palm_esp32(jaw_open = jaw_open);

    for (side = [-1, 1]) {
        translate([0, side * (half_gap + 6), palm_base_len + rail_thick])
            link_gripper_finger(side = side, half_gap = half_gap);
    }

    if (held_book && show_held_book) {
        translate([-70, -max(jaw_open - 2, 26)/2, L3_wrist_to_tip - 25])
            library_book_with_codes(
                code_str = "CS",
                title_str = "Control Systems",
                book_color = [0.16, 0.40, 0.72],
                seed = 7,
                thickness = max(jaw_open - 2, 26)
            );
    }
}


// ============================================================================
// 8. 4-DOF ROBOTIC ARM ASSEMBLY
// ============================================================================
module robotic_arm_4dof(yaw_deg, shoulder_deg, elbow_deg, wrist_deg, jaw_open) {
    turret_height = 54;

    translate([-10, 0, 12])
        high_torque_servo(horn_angle_deg = yaw_deg, show_horn = true);

    rotate([0, 0, yaw_deg]) {
        link1_yaw_turret(shoulder_deg = shoulder_deg);

        translate([0, 0, turret_height]) {
            rotate([0, shoulder_deg, 0]) {
                link2_upper_arm_L1(elbow_deg = elbow_deg);

                translate([0, 0, L1_shoulder_to_elbow]) {
                    rotate([0, elbow_deg, 0]) {
                        link3_forearm_L2(wrist_deg = wrist_deg);

                        translate([0, 0, L2_elbow_to_wrist]) {
                            rotate([0, wrist_deg, 0]) {
                                gripper_with_esp32_cam(jaw_open = jaw_open, held_book = true);
                            }
                        }
                    }
                }
            }
        }
    }
}


// ============================================================================
// 9. COMPLETE DUM-E (LIBBOT) ROBOT ASSEMBLY
// ============================================================================
module dume_libbot_complete() {
    deck_top_z = ground_clearance + base_height; // 94 mm
    arm_mount_x = 42;

    robot_base();

    translate([arm_mount_x, 0, deck_top_z])
        robotic_arm_4dof(
            yaw_deg      = active_yaw,
            shoulder_deg = active_shoulder,
            elbow_deg    = active_elbow,
            wrist_deg    = active_wrist,
            jaw_open     = active_jaw
        );
}


// ============================================================================
// 10. BOOKS WITH DETERMINISTIC 3D QR CODES, 1D BARCODES & SPINE TITLES
// ============================================================================
module qr_and_barcode_label(code_str = "CS", seed = 1) {
    color([0.97, 0.97, 0.97])
    cube([1.2, 24, 58], center = true);

    cell = 2.6;
    color([0.05, 0.05, 0.05])
    translate([-0.6, -3.5 * cell, 8]) {
        for (r = [0 : 6], c = [0 : 6]) {
            is_finder = (r == 0 || r == 6 || c == 0 || c == 6) || (r >= 2 && r <= 4 && c >= 2 && c <= 4 && (r + c + seed) % 2 == 0);
            is_data   = ((r * 7 + c * 3 + seed * 5) % 3 == 0);
            if (is_finder || is_data) {
                translate([0, c * cell, r * cell])
                    cube([0.8, cell * 0.88, cell * 0.88]);
            }
        }
    }

    color([0.05, 0.05, 0.05])
    translate([-0.6, -9, -24]) {
        for (b = [0 : 8]) {
            bar_w = ((b + seed) % 3 == 0) ? 1.4 : 0.75;
            translate([0, b * 2.1, 0])
                cube([0.8, bar_w, 16]);
        }
    }

    color([0.05, 0.05, 0.05])
    translate([-0.7, 0, -5])
        rotate([90, 0, -90])
            linear_extrude(height = 0.8)
                text(code_str, size = 5.5, font = "Liberation Sans:style=Bold", halign = "center", valign = "center");
}

module library_book_with_codes(code_str = "AC", title_str = "Analog Circuits", book_color = [0.75, 0.20, 0.18], seed = 1, thickness = 32) {
    book_d = 150;
    book_w = thickness;
    book_h = 195;

    color(book_color)
    cube([book_d, book_w, book_h]);

    color([0.95, 0.94, 0.90])
    translate([4, 3, 4])
        cube([book_d - 6, book_w - 6, book_h - 8]);

    color([0.98, 0.92, 0.70])
    translate([-0.8, book_w/2, book_h - 26])
        rotate([90, 0, -90])
            linear_extrude(height = 1.2)
                text(code_str, size = 9, font = "Liberation Sans:style=Bold", halign = "center", valign = "center");

    color([0.95, 0.95, 0.95])
    translate([-0.8, book_w/2, book_h * 0.56])
        rotate([90, -90, -90])
            linear_extrude(height = 1.0)
                text(title_str, size = 5.5, font = "Liberation Sans", halign = "center", valign = "center");

    translate([-0.6, book_w/2, 42])
        qr_and_barcode_label(code_str = code_str, seed = seed);
}


// ============================================================================
// 11. DESKTOP PC WORKSTATION ON 20-FOOT DISTANT DROP TABLE
// ============================================================================
module desktop_pc_workstation() {
    translate([0, -90, 0]) {
        color(c_dark_metal) {
            cylinder(h = 6, r = 55);
            translate([-8, -12, 6]) cube([16, 24, 65]);
        }
        translate([8, 0, 145]) {
            color(c_dark_metal)
            cube([14, 240, 150], center = true);
            color(c_screen_glow)
            translate([7.2, 0, 0])
                cube([1, 226, 136], center = true);
            color([0.98, 0.98, 0.98])
            translate([8, 0, 42])
                rotate([90, 0, 90])
                    linear_extrude(height = 1.2)
                        text("DUM-E TELEMETRY", size = 12, font = "Liberation Sans:style=Bold", halign = "center", valign = "center");
            color([0.1, 0.2, 0.3])
            translate([8, 0, 12])
                rotate([90, 0, 90])
                    linear_extrude(height = 1.2)
                        text("/api/robot/state : OK", size = 9, font = "Liberation Mono:style=Bold", halign = "center", valign = "center");
        }
    }

    translate([-20, -255, 0]) {
        color(c_dark_metal)
        cube([175, 88, 195]);
        color(c_screen_glow) {
            translate([176, 44, 58])  rotate([0, 90, 0]) cylinder(h = 2, r = 30);
            translate([176, 44, 132]) rotate([0, 90, 0]) cylinder(h = 2, r = 30);
        }
        color(c_kuka_orange)
        translate([160, 44, 196])
            cylinder(h = 2, r = 5);
    }

    translate([88, -90, 4]) {
        color(c_dark_metal)
        cube([58, 155, 8], center = true);
        color(c_alu_silver)
        for (rx = [-18 : 9 : 18], cy = [-64 : 11 : 64])
            translate([rx, cy, 5])
                cube([7, 8.5, 4], center = true);
    }

    translate([88, 25, 1.5]) {
        color(c_dark_metal)
        cube([70, 62, 3], center = true);
        color(c_kuka_orange)
        translate([0, 0, 8])
            scale([1.4, 0.9, 0.7])
                sphere(r = 16);
    }
}

module drop_table_with_pc() {
    table_w = 720;
    table_d = 420;
    table_h = 280;
    leg_w   = 32;

    color(c_table_wood)
    translate([-table_d/2, -table_w/2, table_h - 22])
        cube([table_d, table_w, 22]);

    color(c_dark_metal)
    for (sx = [-1, 1], sy = [-1, 1]) {
        translate([sx * (table_d/2 - leg_w), sy * (table_w/2 - leg_w), 0])
            cube([leg_w, leg_w, table_h - 22]);
    }

    color(c_kuka_orange)
    translate([table_d/2 - 175, 80, table_h - 21])
        cube([160, 210, 22]);
    color([0.98, 0.98, 0.98])
    translate([table_d/2 - 95, 185, table_h + 1])
        rotate([0, 0, 90])
            linear_extrude(height = 1.2)
                text("PICKUP / DROP ZONE", size = 12, font = "Liberation Sans:style=Bold", halign = "center", valign = "center");

    translate([0, 0, table_h])
        desktop_pc_workstation();
}


// ============================================================================
// 12. DUAL PICKUP & DROP CUPBOARDS (NO SIGNBOARDS, OPEN WORKSPACE IN FRONT)
// ============================================================================
module pickup_drop_slot_guides(num_slots = 4, shelf_w = 560) {
    for (s = [0 : num_slots - 1]) {
        slot_y = -shelf_w/2 + 55 + s * 120;
        color(c_kuka_orange)
        translate([16, slot_y - 4, 0])
            cube([150, 40, 2]);
        color(c_alu_silver) {
            translate([16, slot_y - 6, 0])  cube([145, 3, 18]);
            translate([16, slot_y + 35, 0]) cube([145, 3, 18]);
        }
    }
}

module library_cupboard_populated(cupboard_index = 1) {
    shelf_w = 560;
    shelf_d = 220;
    shelf_h = 680;
    wall_t  = 18;

    color(c_shelf_wood) {
        translate([0, -shelf_w/2, 0]) cube([shelf_d, wall_t, shelf_h]);
        translate([0,  shelf_w/2 - wall_t, 0]) cube([shelf_d, wall_t, shelf_h]);
        translate([shelf_d - wall_t, -shelf_w/2, 0]) cube([wall_t, shelf_w, shelf_h]);
        for (z_lvl = [40, 240, 440, shelf_h - wall_t]) {
            translate([0, -shelf_w/2, z_lvl])
                cube([shelf_d, shelf_w, wall_t]);
        }
    }

    translate([0, 0, 240 + wall_t])
        pickup_drop_slot_guides(num_slots = 4, shelf_w = shelf_w);
    translate([0, 0, 440 + wall_t])
        pickup_drop_slot_guides(num_slots = 4, shelf_w = shelf_w);

    if (cupboard_index == 1) {
        c1_codes  = ["AC", "EDC", "NT"];
        c1_titles = ["Analog Circuits", "Electronic Devices", "Network Theory"];
        c1_colors = [[0.78, 0.20, 0.18], [0.82, 0.45, 0.12], [0.65, 0.18, 0.48]];
        for (i = [0 : 2]) {
            translate([16, -shelf_w/2 + 55 + i * 120, 240 + wall_t + 2])
                library_book_with_codes(
                    code_str   = c1_codes[i],
                    title_str  = c1_titles[i],
                    book_color = c1_colors[i],
                    seed       = i + 1
                );
        }
        translate([16, -shelf_w/2 + 55, 440 + wall_t + 2])
            library_book_with_codes(
                code_str   = "ADC",
                title_str  = "Analog & Digital Comm",
                book_color = [0.20, 0.52, 0.68],
                seed       = 4
            );
    } else {
        c2_t1_codes  = ["FOC", "RASC", "ES"];
        c2_t1_titles = ["Fiber Optic Comm", "Radar & Satellite", "Embedded Systems"];
        c2_t1_colors = [[0.16, 0.58, 0.34], [0.22, 0.48, 0.72], [0.55, 0.32, 0.70]];
        for (i = [0 : 2]) {
            translate([16, -shelf_w/2 + 55 + i * 120, 240 + wall_t + 2])
                library_book_with_codes(
                    code_str   = c2_t1_codes[i],
                    title_str  = c2_t1_titles[i],
                    book_color = c2_t1_colors[i],
                    seed       = i + 10
                );
        }
        c2_t2_codes  = ["IOT", "CN"];
        c2_t2_titles = ["Internet of Things", "Computer Networks"];
        c2_t2_colors = [[0.76, 0.56, 0.14], [0.20, 0.62, 0.58]];
        for (i = [0 : 1]) {
            translate([16, -shelf_w/2 + 55 + (i + 1) * 120, 440 + wall_t + 2])
                library_book_with_codes(
                    code_str   = c2_t2_codes[i],
                    title_str  = c2_t2_titles[i],
                    book_color = c2_t2_colors[i],
                    seed       = i + 20
                );
        }
    }
}

module library_station_environment() {
    translate([560, 440, 0])
        library_cupboard_populated(cupboard_index = 1);

    translate([560, -440, 0])
        library_cupboard_populated(cupboard_index = 2);

    translate([drop_table_x, drop_table_y, 0])
        drop_table_with_pc();

    corridor_len = abs(drop_table_x) + 300;
    color([0.24, 0.26, 0.29])
    translate([drop_table_x / 2, 0, -1.5])
        cube([corridor_len, 420, 3], center = true);

    color(c_kuka_orange)
    for (ft_step = [0 : 1524 : abs(drop_table_x)]) {
        translate([-ft_step, 0, 0.5])
            cube([180, 18, 1], center = true);
    }
}


// ============================================================================
// 13. MAIN SCENE & COPPELIASIM PER-LINK EXPORT DISPATCHER
// ============================================================================
if (render_mode == "full_scene") {
    translate([eff_robot_x, eff_robot_y, 0])
        rotate([0, 0, eff_heading])
            dume_libbot_complete();
    library_station_environment();
} else if (render_mode == "robot_only") {
    dume_libbot_complete();
} else if (render_mode == "arm_only") {
    robotic_arm_4dof(
        yaw_deg      = active_yaw,
        shoulder_deg = active_shoulder,
        elbow_deg    = active_elbow,
        wrist_deg    = active_wrist,
        jaw_open     = active_jaw
    );
} else if (render_mode == "bicchu_badge_only") {
    arm_bicchu_gang_badge();
} else if (render_mode == "base_only") {
    robot_base();
} else if (render_mode == "mecanum_wheel_only") {
    mecanum_wheel_detailed(chirality = 1, wheel_rot_deg = 0, is_left = true);
} else if (render_mode == "gripper_esp32_only") {
    gripper_with_esp32_cam(jaw_open = active_jaw, held_book = true);
} else if (render_mode == "rpi4_only") {
    raspberry_pi_4();
} else if (render_mode == "book_sample_only") {
    library_book_with_codes(code_str = "CS", title_str = "Control Systems", book_color = [0.16, 0.40, 0.72], seed = 7);
} else if (render_mode == "environment_only") {
    library_station_environment();
} else if (render_mode == "coppelia_link0_base") {
    robot_base_shell_no_wheels();
} else if (render_mode == "coppelia_link1_turret") {
    link1_yaw_turret(shoulder_deg = 0);
} else if (render_mode == "coppelia_link2_L1") {
    link2_upper_arm_L1(elbow_deg = 0);
} else if (render_mode == "coppelia_link3_L2") {
    link3_forearm_L2(wrist_deg = 0);
} else if (render_mode == "coppelia_link4_wrist_palm") {
    link4_wrist_palm_esp32(jaw_open = 36);
} else if (render_mode == "coppelia_link5_finger_L") {
    link_gripper_finger(side = 1, half_gap = 18);
} else if (render_mode == "coppelia_link6_finger_R") {
    link_gripper_finger(side = -1, half_gap = 18);
}