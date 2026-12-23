// =====================================================================
//  RC Motor Thrust Test Stand  -  parametric OpenSCAD model
//  Uses one standard "bar" / parallel-beam load cell (e.g. TAL220 5-10 kg)
//  read by an HX711 amplifier.
//
//  Layout (z = up, thrust acts along X):
//    base plate -> column -> [load cell standing vertically] -> motor plate
//  The load cell stands upright so the horizontal thrust bends it in its
//  sensitive direction, while motor weight (axial) and motor torque
//  (sideways bending) fall in directions the cell is designed to reject.
//
//  Set `part` then F6 render + export STL:
//    "assembly"     preview with ghost load cell, motor and prop disc
//    "base"         base + column         (print flat, as exported)
//    "motor_mount"  motor plate           (exported lying on its side)
// =====================================================================

part = "assembly";

// ---------- what you'll test ----------
prop_diam_in  = 12;    // largest prop you plan to test (inches)
prop_margin   = 20;    // mm clearance between prop tip and table

// ---------- load cell (MEASURE YOURS!) ----------
lc_len     = 80;       // length of bar
lc_w       = 12.7;     // width  (Y)
lc_t       = 12.7;     // thickness through the bolt holes (X)
lc_hole1   = 5;        // hole centre distance from each end
lc_hole2   = 20;       // second hole distance from each end
lc_hole_d  = 5.3;      // M5 clearance (use 4.3 for M4 cells)
end_len    = 25;       // length of each clamped end block

// ---------- motor ----------
motor_offset = 30;     // motor axis above the top end of the load cell
slot_r_min   = 8;      // 16 mm pattern
slot_r_max   = 16;     // up to ~32 mm pattern
motor_screw  = 3.4;    // M3
center_hole  = 12;     // shaft / circlip clearance

// ---------- structure ----------
base_t   = 8;
base_len = 155;        // along X
base_wid = 120;        // along Y
base_front = 25;       // how far base reaches in front of column face
col_x    = 30;
col_y    = 40;
pad      = 3;          // spacer so ONLY the end blocks touch the cell
plate_t  = 6;
plate_w  = 50;
rib      = 6;

$fn = 48;

// ---------- derived geometry ----------
R      = prop_diam_in * 25.4 / 2;
h_col  = max(40, R + prop_margin - base_t - (lc_len - end_len + motor_offset));
z0     = base_t + h_col - end_len;          // bottom end of load cell
z_top  = base_t + h_col + 8;                // column top (air gap to cell)
z_m    = z0 + lc_len + motor_offset;        // motor axis height
x_plate = pad + lc_t + pad;                 // motor plate back face
pz0    = z0 + lc_len - end_len;             // motor plate bottom
ptop   = z_m + plate_w/2;

echo(str("Motor axis height above table: ", z_m, " mm"));
echo(str("Prop tip clearance to table:   ", z_m - R, " mm"));

// ---------- helpers ----------
module rbox(l, w, h, r) {
    hull() for (x=[r, l-r], y=[r, w-r]) translate([x, y, 0]) cylinder(r=r, h=h);
}
module xcyl(d, h) rotate([0, 90, 0]) cylinder(d=d, h=h);
module slot(p1, p2, d, h) hull() { translate(p1) cylinder(d=d, h=h); translate(p2) cylinder(d=d, h=h); }

// ---------- base + column ----------
module base() {
    difference() {
        union() {
            translate([base_front - base_len, -base_wid/2, 0]) rbox(base_len, base_wid, base_t, 8);
            translate([-col_x, -col_y/2, 0]) cube([col_x, col_y, z_top]);
            // contact pad for the FIXED end of the load cell
            translate([0, -lc_w/2 - 1, z0]) cube([pad, lc_w + 2, end_len]);
            // rear gussets
            for (y = [-14, 14]) hull() {
                translate([-col_x - 0.1, y - 3, base_t]) cube([0.1, 6, z_top - base_t - 6]);
                translate([-col_x - 70, y - 3, base_t]) cube([0.1, 6, 0.1]);
            }
            // side gussets
            for (s = [-1, 1]) hull() {
                translate([-col_x, s > 0 ? col_y/2 : -col_y/2 - 0.1, base_t]) cube([col_x, 0.1, z_top - base_t - 10]);
                translate([-col_x, s > 0 ? col_y/2 + 35 : -col_y/2 - 35, base_t]) cube([col_x, 0.1, 0.1]);
            }
        }
        // load cell bolts with counterbores from the back
        for (zh = [z0 + lc_hole1, z0 + lc_hole2]) {
            translate([-col_x - 1, 0, zh]) xcyl(lc_hole_d, col_x + pad + 2);
            translate([-col_x - 1, 0, zh]) xcyl(10, col_x - 11);
        }
        // M6 slots to bolt/clamp the stand to a bench
        for (x = [base_front - base_len + 15, base_front - 45], y = [-base_wid/2 + 12, base_wid/2 - 12])
            slot([x - 5, y, -1], [x + 5, y, -1], 6.5, base_t + 2);
        // zip-tie slots for wiring / HX711 board at the rear
        for (x = [-110, -95], y = [-20, 20])
            translate([x, y - 2, -1]) cube([4, 4, base_t + 2]);
    }
}

// ---------- motor plate ----------
module motor_mount() {
    difference() {
        union() {
            // contact boss for the FREE end of the load cell
            translate([pad + lc_t, -lc_w/2 - 1, pz0]) cube([pad + 0.01, lc_w + 2, end_len]);
            translate([x_plate, -plate_w/2, pz0]) cube([plate_t, plate_w, ptop - pz0]);
            // stiffening ribs along both edges
            for (y = [-plate_w/2, plate_w/2 - 3])
                translate([x_plate + plate_t - 0.01, y, pz0]) cube([rib, 3, ptop - pz0]);
        }
        for (zh = [z0 + lc_len - lc_hole1, z0 + lc_len - lc_hole2])
            translate([pad + lc_t - 1, 0, zh]) xcyl(lc_hole_d, pad + plate_t + 3);
        translate([x_plate - 1, 0, z_m]) xcyl(center_hole, plate_t + 2);
        // cross slots: 16x19, 19x19, 25, 30 mm patterns
        for (a = [0, 90, 180, 270]) hull() for (r = [slot_r_min, slot_r_max])
            translate([x_plate - 1, r * cos(a), z_m + r * sin(a)]) xcyl(motor_screw, plate_t + 2);
    }
}

// ---------- ghosts for the assembly preview ----------
module ghosts() {
    color("silver") translate([pad, -lc_w/2, z0]) cube([lc_t, lc_w, lc_len]);      // load cell
    color("dimgray") translate([x_plate + plate_t, 0, z_m]) xcyl(28, 30);          // motor
    color("orange", 0.25) translate([x_plate + plate_t + 32, 0, z_m]) xcyl(2 * R, 1); // prop disc
    color("tan", 0.3) translate([-200, -150, -2]) cube([200 + base_front, 300, 2]); // bench (edge at front)
}

if (part == "assembly") {
    color("steelblue") base();
    color("tomato") motor_mount();
    %ghosts();
} else if (part == "base") {
    base();
} else if (part == "motor_mount") {
    // lie it on its side: strongest layer orientation, no supports
    translate([0, 0, plate_w/2]) rotate([90, 0, 0]) translate([0, 0, -z_m]) motor_mount();
}
