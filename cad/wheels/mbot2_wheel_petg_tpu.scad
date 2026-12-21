// Parametric Single-Pause PETG + TPU 95A Geodesic V-Truss Wheel for Makeblock mBot2
// Prints flat on ANY single-extruder FDM printer with ONE manual filament swap (M600):
//   Z = 0.00 -> 3.00 mm (Layers 1-15 @ 0.20 mm): PETG  (rigid hub, V-truss spokes, rim)
//   Z = 3.00 -> 5.40 mm (Layers 16-27 @ 0.20 mm): TPU 95A (45-deg self-supporting outer tire ONLY)
// Print 2 identical halves per wheel and bolt back-to-back (Z=0 to Z=0) onto stock mBot2 hubs.

$fn = 144;

// --- Primary Parameters ---
od_mm           = 204.0; // 204.0 mm fits 210x250 (Prusa MK4) & 220x220 (Ender 3); use 220.0 mm for 256x256 beds
petg_z_mm       = 3.0;   // PETG thickness per half (assembled core = 6.0 mm)
tpu_flare_z_mm  = 2.0;   // Exact 45 deg flare -> zero supports!
tpu_crown_z_mm  = 0.4;   // Flat outer tread landing (2 layers @ 0.20 mm)
rim_radial_mm   = 5.6;   // PETG rim radial width
tpu_inset_mm    = 0.6;   // TPU inner inset -> 5.0 mm flat chemical weld land
hub_od_mm       = 43.0;  // Clears Makeblock 16 mm square + 32 mm BCD M4 holes
hub_bore_mm     = 12.0;  // Clears stock mBot2 hub boss & M2.5 shaft screw
spoke_w_mm      = 2.4;   // 6x 0.40 mm nozzle lines = solid perimeter truss struts
mid_ring_w_mm   = 2.2;   // Intermediate anti-buckling ring radial width
n_sectors       = 6;     // 6 V-truss pairs = 12 tangential struts
n_tread_sipes   = 48;    // Subtle outer traction sipes
sipe_depth_mm   = 0.45;  // Shallow grip sipes

// Derived radii
r_out       = od_mm / 2.0;
r_petg_out  = r_out - tpu_flare_z_mm;
r_petg_in   = r_petg_out - rim_radial_mm;
r_tpu_in    = r_petg_in + tpu_inset_mm;
r_mid       = 0.56 * r_petg_in;

module petg_truss_2d() {
    difference() {
        union() {
            // Outer structural rim
            difference() {
                circle(r = r_petg_out);
                circle(r = r_petg_in);
            }
            // Filleted interior truss (hub + intermediate ring + 6 V-truss spoke pairs + bosses)
            intersection() {
                circle(r = r_petg_out - 0.8);
                offset(r = -2.2) offset(r = 2.2) union() {
                    circle(d = hub_od_mm);
                    difference() {
                        circle(r = r_mid + mid_ring_w_mm / 2.0);
                        circle(r = r_mid - mid_ring_w_mm / 2.0);
                    }
                    for (k = [0 : n_sectors - 1]) {
                        th_apex = 360.0 * k / n_sectors;
                        th_mid  = th_apex + 180.0 / n_sectors;
                        p_rim = [(r_petg_in + 1.5) * cos(th_apex), (r_petg_in + 1.5) * sin(th_apex)];
                        for (sgn = [-1, 1]) {
                            th_h = th_apex + sgn * 36.0;
                            p_hub = [(hub_od_mm / 2.0 - 2.0) * cos(th_h), (hub_od_mm / 2.0 - 2.0) * sin(th_h)];
                            hull() {
                                translate(p_hub) circle(d = spoke_w_mm, $fn = 16);
                                translate(p_rim) circle(d = spoke_w_mm, $fn = 16);
                            }
                        }
                        // Rim M3 clamp boss
                        translate([(r_petg_in - 2.2) * cos(th_apex), (r_petg_in - 2.2) * sin(th_apex)])
                            circle(r = 4.2, $fn = 24);
                        // 1.75 mm filament dowel boss on mid-ring
                        translate([r_mid * cos(th_mid), r_mid * sin(th_mid)])
                            circle(r = 2.8, $fn = 20);
                    }
                }
            }
        }
        // Center shaft clearance bore
        circle(d = hub_bore_mm, $fn = 36);
        // Makeblock 16 mm square M4 pattern (±8, ±8 mm)
        for (sx = [-8, 8], sy = [-8, 8])
            translate([sx, sy]) circle(d = 4.3, $fn = 24);
        // Makeblock 32 mm BCD orthogonal M4 pattern
        for (a = [0, 90, 180, 270])
            rotate([0, 0, a]) translate([16, 0]) circle(d = 4.3, $fn = 24);
        // Rim M3 clamp holes + 1.75 mm filament alignment dowel holes
        for (k = [0 : n_sectors - 1]) {
            th_apex = 360.0 * k / n_sectors;
            th_mid  = th_apex + 180.0 / n_sectors;
            translate([(r_petg_in - 2.2) * cos(th_apex), (r_petg_in - 2.2) * sin(th_apex)])
                circle(d = 3.2, $fn = 20);
            translate([r_mid * cos(th_mid), r_mid * sin(th_mid)])
                circle(d = 1.95, $fn = 16);
        }
    }
}

module tpu_tire_ring() {
    difference() {
        union() {
            // 45-degree self-supporting flare
            translate([0, 0, petg_z_mm])
                cylinder(h = tpu_flare_z_mm, r1 = r_petg_out, r2 = r_out);
            // Outer cylindrical tread crown
            translate([0, 0, petg_z_mm + tpu_flare_z_mm])
                cylinder(h = tpu_crown_z_mm, r = r_out);
        }
        // Inner tire bore
        translate([0, 0, petg_z_mm - 0.1])
            cylinder(h = tpu_flare_z_mm + tpu_crown_z_mm + 0.2, r = r_tpu_in);
        // 48 subtle radial traction sipes on outer crown
        for (i = [0 : n_tread_sipes - 1]) {
            rotate([0, 0, 360.0 * i / n_tread_sipes])
                translate([r_out, 0, petg_z_mm + tpu_flare_z_mm * 0.45])
                    rotate([0, 0, 45])
                        cube([sipe_depth_mm * 1.414, sipe_depth_mm * 1.414, tpu_flare_z_mm + tpu_crown_z_mm], center = false);
        }
    }
}

// --- Complete Single Wheel Half (print 2x per wheel) ---
union() {
    linear_extrude(height = petg_z_mm) petg_truss_2d();
    tpu_tire_ring();
}
