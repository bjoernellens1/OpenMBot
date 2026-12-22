// Parametric Single-Pause PETG + TPU 95A Geodesic V-Truss Wheel for Makeblock mBot2
// Audit-hardened v2 (matches generate_petg_tpu_wheel.py & MBOT2.STEP):
//   Z = 0.00 -> 3.00 mm (Layers 1-15 @ 0.20 mm): PETG  (hub, V-truss spokes, rim)
//   Z = 3.00 -> 6.00 mm (Layers 16-30 @ 0.20 mm): TPU 95A (45-deg flare + 1.0 mm crown)
// Print 2 identical halves per wheel and bolt back-to-back (Z=0 to Z=0) with:
//   - 4x M4x20 screws + nuts + washers through stock 8 mm mBot2 plastic wheel rim (14 mm total stack)
//   - 6x M3x10 screws + nuts on inward-shifted rim clamp bosses (5.8 mm bolt-to-TPU clearance)
//   - 2x opposite 1.75 mm filament locating pins (Ø1.85 mm) + 4 relieved holes (Ø2.15 mm)

$fn = 288;

// --- Primary Parameters (synchronized with generate_petg_tpu_wheel.py) ---
od_mm              = 204.0;  // 204.0 mm fits 210x250 / 220x220 beds; use 220.0 mm for 256x256 beds
petg_z_mm          = 3.0;    // PETG thickness per half (assembled core = 6.0 mm)
tpu_flare_z_mm     = 2.0;    // Exact 45 deg flare -> zero supports
tpu_crown_z_mm     = 1.0;    // 1.0 mm flat crown per half -> 2.0 mm combined full-radius tread width
rim_radial_mm      = 5.6;    // PETG structural rim radial width
tpu_inset_mm       = 0.6;    // TPU inner wall inset -> 5.0 mm flat chemical weld land
hub_od_mm          = 43.0;   // Clears STEP 15.84 mm square + 31.68 mm cross BCD M4 holes
hub_bore_mm        = 10.5;   // Ø10.5 mm locating bore (+0.15 mm radial clearance on Ø10.2 mm STEP boss)
m4_hole_d_mm       = 4.4;    // Ø4.4 mm through-bolt clearance (covers 15.84 mm STEP & 16.0 mm grid)
hub_sq_half_mm     = 7.920;  // MBOT2.STEP 15.84 mm square half-pitch
hub_cross_r_mm     = 15.840; // MBOT2.STEP 31.68 mm cross BCD radius
spoke_w_mm         = 2.4;    // 3x 0.40-0.42 mm perimeters = solid truss struts
mid_ring_w_mm      = 2.2;    // Intermediate anti-buckling ring radial width
n_sectors          = 6;      // 6 V-truss pairs = 12 tangential struts + 6 rim clamp bosses
rim_bolt_inset_mm  = 5.2;    // Bolt center 5.2 mm inside r_petg_in -> 5.8 mm clear of TPU inner wall
rim_boss_r_mm      = 4.2;    // Ø8.4 mm boss around Ø3.2 mm M3 clearance hole

// Derived radii
r_out       = od_mm / 2.0;
r_petg_out  = r_out - tpu_flare_z_mm;
r_petg_in   = r_petg_out - rim_radial_mm;
r_tpu_in    = r_petg_in + tpu_inset_mm;
r_rim_bolt  = r_petg_in - rim_bolt_inset_mm;
r_mid       = 0.56 * r_petg_in;

module petg_truss_2d() {
    difference() {
        union() {
            // Outer structural rim
            difference() {
                circle(r = r_petg_out);
                circle(r = r_petg_in);
            }
            // Filleted interior truss (hub + mid-ring + 6 V-truss pairs + inward-shifted M3 bosses)
            intersection() {
                circle(r = r_petg_out - 0.8);
                offset(r = -2.2) offset(r = 2.2) union() {
                    circle(d = hub_od_mm, $fn = 64);
                    difference() {
                        circle(r = r_mid + mid_ring_w_mm / 2.0, $fn = 96);
                        circle(r = r_mid - mid_ring_w_mm / 2.0, $fn = 96);
                    }
                    for (k = [0 : n_sectors - 1]) {
                        th_apex = 360.0 * k / n_sectors;
                        th_mid  = th_apex + 180.0 / n_sectors;
                        p_rim  = [(r_petg_in + 1.5) * cos(th_apex), (r_petg_in + 1.5) * sin(th_apex)];
                        p_boss = [r_rim_bolt * cos(th_apex), r_rim_bolt * sin(th_apex)];
                        // Radial bridge tying inward M3 boss cleanly to structural rim
                        hull() {
                            translate(p_boss) circle(r = 2.2, $fn = 20);
                            translate(p_rim)  circle(r = 2.2, $fn = 20);
                        }
                        for (sgn = [-1, 1]) {
                            th_h = th_apex + sgn * 36.0;
                            p_hub = [(hub_od_mm / 2.0 - 2.0) * cos(th_h), (hub_od_mm / 2.0 - 2.0) * sin(th_h)];
                            hull() {
                                translate(p_hub)  circle(d = spoke_w_mm, $fn = 16);
                                translate(p_boss) circle(d = spoke_w_mm, $fn = 16);
                            }
                        }
                        // Rim M3 clamp boss (5.8 mm axis-to-TPU clearance)
                        translate(p_boss) circle(r = rim_boss_r_mm, $fn = 28);
                        // Mid-ring 1.75 mm filament dowel boss
                        translate([r_mid * cos(th_mid), r_mid * sin(th_mid)])
                            circle(r = 2.8, $fn = 20);
                    }
                }
            }
        }
        // Center locating bore (Ø10.5 mm registers onto Ø10.2 mm STEP hub boss)
        circle(d = hub_bore_mm, $fn = 48);
        // MBOT2.STEP 15.84 mm square M4 pattern (±7.920, ±7.920 mm)
        for (sx = [-hub_sq_half_mm, hub_sq_half_mm], sy = [-hub_sq_half_mm, hub_sq_half_mm])
            translate([sx, sy]) circle(d = m4_hole_d_mm, $fn = 28);
        // MBOT2.STEP 31.68 mm cross BCD M4 pattern
        for (a = [0, 90, 180, 270])
            rotate([0, 0, a]) translate([hub_cross_r_mm, 0]) circle(d = m4_hole_d_mm, $fn = 28);
        // Rim M3 clamp holes + reflection-symmetric kinematic 2-pin locating (k=1,4 = 90/270 deg tight Ø1.85)
        for (k = [0 : n_sectors - 1]) {
            th_apex = 360.0 * k / n_sectors;
            th_mid  = th_apex + 180.0 / n_sectors;
            translate([r_rim_bolt * cos(th_apex), r_rim_bolt * sin(th_apex)])
                circle(d = 3.2, $fn = 24);
            pin_d = (k == 1 || k == 4) ? 1.85 : 2.15;
            translate([r_mid * cos(th_mid), r_mid * sin(th_mid)])
                circle(d = pin_d, $fn = 20);
        }
    }
}

module tpu_tire_ring() {
    difference() {
        union() {
            // 45-degree self-supporting flare
            translate([0, 0, petg_z_mm])
                cylinder(h = tpu_flare_z_mm, r1 = r_petg_out, r2 = r_out);
            // Smooth 1.0 mm outer cylindrical tread crown (2.0 mm combined per wheel)
            translate([0, 0, petg_z_mm + tpu_flare_z_mm])
                cylinder(h = tpu_crown_z_mm, r = r_out);
        }
        // Inner tire bore
        translate([0, 0, petg_z_mm - 0.1])
            cylinder(h = tpu_flare_z_mm + tpu_crown_z_mm + 0.2, r = r_tpu_in);
    }
}

// --- Complete Single Wheel Half (print 2x per wheel; M600 pause at Z = 3.00 mm) ---
union() {
    linear_extrude(height = petg_z_mm) petg_truss_2d();
    tpu_tire_ring();
}
