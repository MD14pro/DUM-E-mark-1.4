// ============================================================================
// DUM-E Mark 2 (Z-Lift 1.0 kg Edition) — Parametric OpenSCAD Model
// ============================================================================
// Matches Verified Hardware & Cupboard Specs:
//   - Base Chassis: 350 x 300 mm (8mm ply/acrylic), 4x Johnson 300RPM + 80mm Mecanum
//   - Rear Counterweight: 3S 2200mAh 30C LiPo + Arduino UNO Q 2GB at rear (x=-125mm)
//   - Vertical Z-Lift Mast: 2x 600mm 8mm Smooth Rods + 600mm T8 Lead Screw + NEMA 17
//   - Carriage: 4x LM8UU bearings + MG996R Horizontal Puller + Parallel Gripper
//   - Real Almari: 838mm W (2'9") x 914mm H (3'0") | 6.5" kickplate + 1' R1 + 5" div + 1' R2
// ============================================================================

render_mode = "full_scene"; // ["full_scene", "robot_only", "almari_only"]
zlift_height_mm = 200;      // [155:5:685] (155=Rack1, 200=Travel, 685=Rack2)
slide_extend_mm = 0;        // [0:5:160]
gripper_gap_mm = 40;        // [8:2:65]
show_held_book = true;
$fn = 36;

// --- Chassis & Wheels ---
base_L = 350; base_W = 300; base_T = 8;
wheel_D = 80; wheel_W = 38;
wheel_X = 145; wheel_Y = 165;
deck_Z = 48;

module wheel(x, y) {
    translate([x, y, wheel_D/2])
        rotate([90, 0, 0])
        color([0.12, 0.12, 0.14])
        cylinder(d=wheel_D, h=wheel_W, center=true);
}

module dume_zlift_robot() {
    // 4x 80mm Mecanum wheels
    wheel( wheel_X,  wheel_Y);
    wheel( wheel_X, -wheel_Y);
    wheel(-wheel_X,  wheel_Y);
    wheel(-wheel_X, -wheel_Y);

    // 350x300mm 8mm base plate
    translate([0, 0, deck_Z])
        color([0.16, 0.18, 0.22])
        cube([base_L, base_W, base_T], center=true);

    // Rear 3S 30C LiPo counterweight (x = -125 mm)
    translate([-125, 0, deck_Z + base_T/2 + 14])
        color([0.95, 0.45, 0.05])
        cube([105, 36, 26], center=true);

    // Arduino UNO Q 2GB + 2x XL4015 + 2x L298N
    translate([-60, 0, deck_Z + base_T/2 + 8])
        color([0.05, 0.48, 0.55])
        cube([70, 55, 14], center=true);

    // NEMA 17 Stepper at center (x = 0)
    translate([0, 0, deck_Z + base_T/2 + 24])
        color([0.15, 0.15, 0.18])
        cube([42, 42, 48], center=true);

    // 600mm T8 Lead Screw (center) + 2x 600mm 8mm Smooth Guide Rods (y = +/- 55mm)
    translate([0, 0, deck_Z + 48 + 300])
        color([0.75, 0.78, 0.82])
        cylinder(d=8, h=600, center=true);
    for (sy = [-55, 55]) {
        translate([0, sy, deck_Z + 45 + 300])
            color([0.85, 0.87, 0.90])
            cylinder(d=8, h=600, center=true);
    }

    // Z-Carriage + 4x LM8UU + Horizontal Puller + Gripper
    translate([0, 0, zlift_height_mm]) {
        // Carriage block
        translate([30, 0, 0])
            color([0.92, 0.42, 0.06])
            cube([65, 140, 45], center=true);

        // Horizontal Puller Slide + Parallel Gripper
        translate([85 + slide_extend_mm, 0, 0]) {
            color([0.20, 0.22, 0.25])
                cube([110, 60, 12], center=true);
            for (fy = [-gripper_gap_mm/2 - 6, gripper_gap_mm/2 + 6]) {
                translate([65, fy, 0])
                    color([0.80, 0.82, 0.85])
                    cube([60, 12, 30], center=true);
            }
            if (show_held_book) {
                translate([75, 0, 0])
                    color([0.15, 0.55, 0.35])
                    cube([150, 38, 195], center=true);
            }
        }
    }
}

module almari_cupboard() {
    // Real Almari: Outer W=838mm (2'9"), Inner W=787mm (2'7"), Total H=914mm (3'0")
    // Depth = 300mm, positioned at X = +235mm in front of robot
    cx = 235;
    wall = (838 - 787) / 2; // 25.5mm side walls
    depth = 300;
    color([0.56, 0.38, 0.22]) {
        // Left & Right walls
        translate([cx + depth/2, -838/2 + wall/2, 914/2]) cube([depth, wall, 914], center=true);
        translate([cx + depth/2,  838/2 - wall/2, 914/2]) cube([depth, wall, 914], center=true);
        // Back wall
        translate([cx + depth - 10, 0, 914/2]) cube([20, 838, 914], center=true);
        // 6.5" (165mm) kickplate floor
        translate([cx + depth/2, 0, 165/2]) cube([depth, 787, 165], center=true);
        // 5" (127mm) middle divider (from 470mm to 597mm)
        translate([cx + depth/2, 0, 470 + 127/2]) cube([depth, 787, 127], center=true);
        // 0.5" (13mm) top lip (901mm to 914mm)
        translate([cx + depth/2, 0, 901 + 13/2]) cube([depth, 787, 13], center=true);
    }
}

if (render_mode == "full_scene") {
    dume_zlift_robot();
    almari_cupboard();
} else if (render_mode == "robot_only") {
    dume_zlift_robot();
} else {
    almari_cupboard();
}
