// Parametric Large-Wheel Accessories for Makeblock mBot2 (Audit-Hardened v2)
// Synchronized with cad/wheels/generate_accessories.py & MBOT2.STEP datums:
//   1. "spacer_204" / "spacer_220": Side-printed PETG caster + quad drop-spacer
//      (Print X = robot Z [0..H], Print Y = robot Y [-14.5..+14.5], Print Z = robot X - 48.142 [0..30 mm]).
//      Anchored on exact STEP shared screw datum (X=72.142, Y=+/-8.0 mm):
//        - Top flange: TWO parallel +X-opening quick-detach M4 U-slots (slide straight -X to remove!).
//        - Bottom flange: CLOSED 45-deg gable-roofed M4 holes preserving intact stock caster + quad stack.
//        - Uniform >= 3.4 mm walls, 7.0 mm clear behind bolts, <= 45.0 deg max overhang (0 supports!).
//   2. "shim_2mm": Optional 2.0 mm PETG leveling shim matching shared (72.142, +/-8.0) flange.
//   3. "nose_skid": Positively retained 100% TPU 95A nose-skid bumper (for 2-wheel balancing/looping).
//      Centered on STEP ear hole (96.0, 0.0) with CLOSED 45-deg teardrop M4 holes, Ø7.7 mm eccentric
//      locating bosses into Ø8.0 mm ear holes, and dual Ø3.7 mm anti-rotation bosses into STEP
//      Ø4.2 mm hex-ring holes (89.072, +/-4.0 mm). <= 45.0 deg max overhang (0 supports!).

$fn = 64;

// Select part: "spacer_204", "spacer_220", "shim_2mm", or "nose_skid"
part = "spacer_204";

module caster_drop_spacer(H = 69.75) {
    half_y    = 14.5;
    ft        = 4.6;
    side_web  = 4.0;
    rib_h     = 3.6;
    slot_w    = 4.4;
    w_back    = 3.4;
    w_truss   = 17.0;  // 7.0 mm clear behind bolt center at w = 24.0
    w_bolt0   = 21.8;
    w_bolt1   = 26.2;
    w_bot_end = 31.4;  // robot X = 79.54 mm -> 3.0 mm front gable ligament & +6.10 mm clear of STEP quad connector!
    w_top_end = 30.0;  // robot X = 78.14 mm -> inside STEP front chassis flange [66.14..79.0]

    u_r1 = ft + (H - 2 * ft) / 3.0;
    u_r2 = ft + 2.0 * (H - 2 * ft) / 3.0;
    y_in = half_y - side_web;

    difference() {
        union() {
            // Solid 3.4 mm rear back-plate on print bed (Z = 0..3.4 mm)
            translate([0, -half_y, 0]) cube([H, 2 * half_y, w_back]);
            // Ribbed spine (Z = 3.4..17.0 mm) with 3 rounded pockets
            translate([0, 0, w_back]) linear_extrude(height = w_truss - w_back) difference() {
                translate([0, -half_y]) square([H, 2 * half_y]);
                for (seg = [
                    [ft, u_r1 - rib_h / 2],
                    [u_r1 + rib_h / 2, u_r2 - rib_h / 2],
                    [u_r2 + rib_h / 2, H - ft]
                ])
                    offset(r = 1.2) offset(r = -1.2)
                        translate([seg[0], -y_in]) square([seg[1] - seg[0], 2 * y_in]);
            }
            // Bottom flange extending to w_bot_end (Z = 17.0..29.4 mm)
            translate([0, -half_y, w_truss]) cube([ft, 2 * half_y, w_bot_end - w_truss]);
            // Top flange extending to w_top_end (Z = 17.0..30.0 mm)
            translate([H - ft, -half_y, w_truss]) cube([ft, 2 * half_y, w_top_end - w_truss]);
        }
        // Top parallel +X-opening quick-detach M4 U-slots at Y = +/-8.0 (Z = 21.8..30.0 mm -> 0 deg!)
        for (sy = [-8.0, 8.0])
            translate([H - ft - 0.5, sy - slot_w / 2, w_bolt0])
                cube([ft + 1.0, slot_w, w_top_end - w_bolt0 + 1.0]);
        // Bottom CLOSED M4 holes at Y = +/-8.0 with exact 45-deg gable roofs (Z = 21.8..28.4 mm)
        for (sy = [-8.0, 8.0])
            translate([-0.5, 0, 0]) rotate([0, 90, 0]) linear_extrude(height = ft + 1.0)
                polygon([
                    [-w_bolt0, sy - slot_w / 2],
                    [-w_bolt1, sy - slot_w / 2],
                    [-(w_bolt1 + slot_w / 2), sy],
                    [-w_bolt1, sy + slot_w / 2],
                    [-w_bolt0, sy + slot_w / 2]
                ]);
    }
}

module caster_shim_2mm() {
    linear_extrude(height = 2.0) difference() {
        offset(r = 1.5) offset(r = -1.5) translate([-6.0, -14.5]) square([11.4, 29.0]);
        for (sy = [-8.0, 8.0]) translate([0, sy]) circle(d = 4.4, $fn = 32);
    }
}

module eccentric_boss(cx, cz, r_base, sgn) {
    // Eccentric frustum: base at |Y|=43.5 already fits inside hole radius (zero collision across full 0..0.5 mm clamp stroke!)
    arm_y_out = 43.5;
    p_tot = 1.3;
    r_tip  = r_base - 0.51 * p_tot;
    cz_tip = cz + 0.51 * p_tot;
    y0 = sgn * arm_y_out;
    y1 = sgn * (arm_y_out + p_tot);
    hull() {
        translate([cx, y0, cz])     rotate([90, 0, 0]) cylinder(h = 0.02, r = r_base, center = true, $fn = 32);
        translate([cx, y1, cz_tip]) rotate([90, 0, 0]) cylinder(h = 0.02, r = r_tip,  center = true, $fn = 32);
    }
}

module teardrop_hole_xz(cx, cz, r, len_y) {
    // Exact sharp 45-deg teardrop roof (zero >45-deg roof facets!)
    pts = concat(
        [for (i = [0 : 24]) [cx + r * cos(135 + 270 * i / 24), cz + r * sin(135 + 270 * i / 24)]],
        [[cx, cz + r * sqrt(2)]]
    );
    rotate([90, 0, 0]) linear_extrude(height = len_y, center = true)
        polygon(pts);
}

module tpu_nose_skid() {
    // Prints flat in 100% TPU 95A (<= 45.0 deg max overhang, zero supports).
    // Arms tuck inside aluminum side plates (|Y|=38.5..43.5 -> 0.50 mm slip clearance vs 44.0 mm).
    x_ear = 96.0;
    x_key = 96.0 - 8.0 * cos(30); // 89.072 mm (exact STEP 60-deg hex-ring holes!)
    z_c   = 8.0;                  // Z_axle = 0.0 mm

    difference() {
        union() {
            linear_extrude(height = 16.0)
                offset(r = -2.2) offset(r = 2.2) union() {
                    translate([108.5, -43.5]) square([8.3, 87.0]);
                    translate([84.2, 38.5])   square([26.8, 5.0]);
                    translate([84.2, -43.5])  square([26.8, 5.0]);
                    intersection() {
                        translate([95.0, 0]) circle(r = 23.5);
                        translate([108.5, -34.0]) square([11.5, 68.0]);
                    }
                }
            // Eccentric self-supporting locating bosses (Ø7.7 into Ø8.0 ear; dual Ø3.7 into Ø4.2 hex holes)
            for (sgn = [-1, 1]) {
                eccentric_boss(x_ear, z_c, 3.85, sgn);
                eccentric_boss(x_key, z_c - 4.0, 1.85, sgn);
                eccentric_boss(x_key, z_c + 4.0, 1.85, sgn);
            }
        }
        // Closed 45-deg teardrop M4 through-holes at (X=96.0, Z=8.0)
        for (sgn = [-1, 1])
            translate([0, sgn * 41.7, 0]) teardrop_hole_xz(x_ear, z_c, 2.2, 10.0);
    }
}

if (part == "spacer_204")      caster_drop_spacer(69.75);
else if (part == "spacer_220") caster_drop_spacer(77.75);
else if (part == "shim_2mm")   caster_shim_2mm();
else if (part == "nose_skid")  tpu_nose_skid();
