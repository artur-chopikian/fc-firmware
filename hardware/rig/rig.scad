// Three-axis test gimbal for the Angel30 (3", 149 mm wheelbase), after the CircuitDigest
// mini-drone rig, redrawn larger and stiffer. Every size is a parameter below.
//
// Axes meet at the origin: yaw about Z (outer ring on the base), roll about X (mid ring in
// the outer ring), pitch about Y (drone holder in the mid ring). The drone's centre of mass
// must sit at the origin, or the gimbal tips on its own.
//
// Export one part:  openscad -D 'part="mid_ring_segment"' -o out.stl rig.scad
// See it whole:     open in OpenSCAD and press F5 (part = "assembly").

part = "assembly"; // assembly | outer_ring_pivot | outer_ring_top | outer_ring_bottom
                   // | mid_ring_pin | mid_ring_bearing | holder | base | outer_splice | mid_splice | collar

// ---- the drone --------------------------------------------------------------------------
prop_reach   = 149 / 2 + 76 / 2;  // centre to prop tip: half the wheelbase + a 3" prop radius
drone_clear  = 14;                // prop tip to the mid ring
drop         = 20;                // holder plate top below the pitch axis: the drone's CoM
                                  // height above its frame bottom. Measure and set

// ---- rings ------------------------------------------------------------------------------
ring_w       = 12;   // radial width
ring_t       = 12;   // axial thickness
gap          = 3;    // between nested parts at a pivot
segments     = 4;    // pieces per ring, joined at 45 deg + k * 90 deg (a quarter fits 220 mm);
                     // the part list below assumes 4

mid_r_in     = prop_reach + drone_clear;   // 127
mid_r_out    = mid_r_in + ring_w;          // 139
outer_r_in   = mid_r_out + gap;            // 142
outer_r_out  = outer_r_in + ring_w;        // 154
holder_r     = mid_r_in - gap;             // holder end faces

// ---- hardware ---------------------------------------------------------------------------
// Pivots: 623 (3 x 10 x 4) pressed into the outer member, M3 bolt and a washer on the inner
// race, a collar, a nut on the inner member. Yaw: 608ZZ (8 x 22 x 7) in the foot, M8.
// All of it is sold at epicentrk.ua - the list is in README.md.
brg_d        = 10.1;  brg_w = 4;      // 623ZZ seat, a press fit on most printers
brg_pass     = 8;                     // hole past the seat: clears the collar, holds the outer race
m3           = 3.3;   m3_nut = 5.7;   m3_nut_h = 3;
collar_d     = 5.5;                   // touches the inner race only
yaw_d        = 22.1;  yaw_w = 7;      // 608ZZ seat
yaw_pass     = 17;                    // under the 608: holds the outer race, clears an M8 washer (16)
m8           = 8.4;   m8_nut = 13.2;  m8_nut_h = 6.5;
tie          = 4;                     // zip-tie holes for locking an axis

boss_l       = 22;    // boss length along the ring
boss_t       = 16;    // boss thickness across the ring
splice_deg   = 24;    // splice plate span, centred on a joint
splice_t     = 4;

// ---- base -------------------------------------------------------------------------------
yaw_block_h  = 8;                                  // below the outer ring
yaw_top      = -(outer_r_out + yaw_block_h);       // block bottom
post_top     = yaw_top - 1.6 - 0.4;                // an M8 washer as the yaw collar, + clearance
base_t       = 8;
post_h       = yaw_w + 3 + 15;                     // seat, lip, room for the M8 head
foot         = [140, 60];                          // clamped to a table edge, or screwed down
foot_x0      = -25;                                // the post sits at x = 0, the foot runs to +x

$fn = 64;

// ---- helpers ----------------------------------------------------------------------------
module hex(af, h) { cylinder(d = af / cos(30), h = h, $fn = 6); }

// A ring in the XY plane, from angle a0 to a1.
module arc(r_in, r_out, t, a0, a1) {
    rotate([0, 0, a0]) rotate_extrude(angle = a1 - a0, $fn = 360)
        translate([r_in, -t / 2]) square([r_out - r_in, t]);
}

// Local frame at angle a on radius r: x radial, y tangential, z axial.
module at(a, r) { rotate([0, 0, a]) translate([r, 0, 0]) children(); }

module boss_block(a, r_in, r_out) {
    at(a, r_in) translate([0, -boss_l / 2, -boss_t / 2]) cube([r_out - r_in, boss_l, boss_t]);
}

// Bearing side of a pivot: seat open at the outer face, a narrower hole the rest of the way.
module bearing_cut(a, r_in, r_out) {
    at(a, r_in - 1) rotate([0, 90, 0]) cylinder(d = brg_pass, h = r_out - r_in + 2);
    at(a, r_out - brg_w) rotate([0, 90, 0]) cylinder(d = brg_d, h = brg_w + 1);
}

// Bolt side of a pivot: M3 through, the nut trapped at the inner face.
module pin_cut(a, r_in, r_out) {
    at(a, r_in - 1) rotate([0, 90, 0]) cylinder(d = m3, h = r_out - r_in + 2);
    at(a, r_in - 0.01) rotate([0, 90, 0]) rotate([0, 0, 30]) hex(m3_nut, m3_nut_h);
}

// Two axial zip-tie holes either side of a boss.
module tie_cut(a, r_mid) {
    for (s = [-1, 1]) at(a, r_mid) translate([0, s * (boss_l / 2 + 5), -50]) cylinder(d = tie, h = 100);
}

module splice_holes(r_in, r_out, a) {
    for (d = [-splice_deg / 2 + 4, -4, 4, splice_deg / 2 - 4])
        at(a + d, (r_in + r_out) / 2) translate([0, 0, -50]) cylinder(d = m3, h = 100);
}

function joints() = [for (k = [0 : segments - 1]) 45 + k * 360 / segments];

// ---- rings ------------------------------------------------------------------------------
// bearing_at / pin_at: boss angles; extra(): more solid; extra_cut(): more holes.
module ring(r_in, r_out, a0, a1, bearing_at, pin_at) {
    difference() {
        union() {
            arc(r_in, r_out, ring_t, a0, a1);
            for (a = concat(bearing_at, pin_at)) if (a >= a0 && a <= a1) boss_block(a, r_in, r_out);
            children(0);
        }
        for (a = bearing_at) bearing_cut(a, r_in, r_out);
        for (a = pin_at) pin_cut(a, r_in, r_out);
        for (a = concat(bearing_at, pin_at)) tie_cut(a, (r_in + r_out) / 2);
        for (j = joints()) splice_holes(r_in, r_out, j);
    }
}

// Mid ring: pins at 0/180 (roll, to the outer ring), bearings at 90/270 (pitch, the holder).
module mid_ring(a0 = 0, a1 = 360) { ring(mid_r_in, mid_r_out, a0, a1, [90, 270], [0, 180]) union(); }

// Outer ring, drawn in XY and stood up in XZ: bearings at 0/180 (roll), the yaw block at 270.
module outer_ring(a0 = 0, a1 = 360) {
    difference() {
        ring(outer_r_in, outer_r_out, a0, a1, [0, 180], []) {
            if (a0 <= 270 && a1 >= 270)
                at(270, outer_r_in) translate([0, -15, -15]) cube([outer_r_out - outer_r_in + yaw_block_h, 30, 30]);
        }
        if (a0 <= 270 && a1 >= 270) {
            at(270, outer_r_in - 1) rotate([0, 90, 0]) cylinder(d = m8, h = 40);
            at(270, outer_r_in - 0.01) rotate([0, 90, 0]) hex(m8_nut, m8_nut_h);
            for (s = [-1, 1]) at(270, outer_r_out) translate([2, s * 10, -50]) cylinder(d = tie, h = 100); // yaw lock
        }
    }
}

module splice(r_in, r_out) {
    difference() {
        arc(r_in, r_out, splice_t, -splice_deg / 2, splice_deg / 2);
        splice_holes(r_in, r_out, 0);
    }
}

// ---- holder -----------------------------------------------------------------------------
// End blocks on the pitch axis; an arm under each drops to a plate the frame straps onto.
// Near the ends the mid ring passes only ~27 mm from the pitch axis, so everything below
// the axis stays inboard of y = 107; the end blocks reach out alone, and their nuts drop
// in from the top through a slot.
module holder() {
    plate = [50, 80, 5];   // narrow in X, so the holder fits a 220 mm bed diagonally
    end_r0 = holder_r - ring_w;
    blk_y0 = holder_r - 29;
    arm_z = -drop - plate[2];
    difference() {
        union() {
            translate([-plate[0] / 2, -plate[1] / 2, arm_z]) cube(plate);
            for (m = [0, 1]) mirror([0, m, 0]) {
                translate([-6, 0, arm_z]) cube([12, blk_y0 + 12, 8]);                        // arm
                translate([-20, blk_y0, arm_z]) cube([40, 12, 8]);                           // crossbar
                for (x = [10, -18]) translate([x, blk_y0, arm_z]) cube([8, 12, -arm_z - boss_t / 2]); // risers
                translate([-20, blk_y0, -boss_t / 2]) cube([40, holder_r - blk_y0, boss_t]); // end block
            }
        }
        for (m = [0, 1]) mirror([0, m, 0]) {
            translate([0, blk_y0 - 1, 0]) rotate([-90, 0, 0]) cylinder(d = m3, h = 50);    // bolt
            translate([-m3_nut / 2, end_r0 - m3_nut_h, -m3_nut / 2 - 0.5]) cube([m3_nut, m3_nut_h, 20]); // nut slot
            for (x = [-14, 14]) translate([x, end_r0 + ring_w / 2, -50]) cylinder(d = tie, h = 100);
        }
        for (y = [-24, 24]) translate([-13, y - 1.5, -50]) cube([26, 3, 100]);           // strap slots
    }
}

// ---- base -------------------------------------------------------------------------------
// The foot: the 608 post on a strip that a clamp holds to the table edge, so no plate.
module base() {
    z0 = post_top - post_h - base_t;
    difference() {
        union() {
            translate([foot_x0, -foot[1] / 2, z0]) cube([foot[0], foot[1], base_t]);
            translate([0, 0, post_top - post_h]) cylinder(d = 34, h = post_h);
            translate([0, 0, post_top - 4]) cylinder(d = 50, h = 4);   // flange for the yaw lock
            hull() {                                                   // rib from the post along the strip
                translate([0, -4, post_top - 6]) cube([1, 8, 1]);
                translate([0, -4, z0]) cube([75, 8, base_t]);
            }
        }
        translate([0, 0, post_top - yaw_w]) cylinder(d = yaw_d, h = yaw_w + 1);    // 608 seat
        translate([0, 0, z0 - 1]) cylinder(d = yaw_pass, h = post_h + base_t);     // to the M8 head
        for (s = [-1, 1]) translate([s * 20, 10, post_top - 10]) cylinder(d = tie, h = 20); // yaw lock
        for (x = [-15, foot_x0 + foot[0] - 10], y = [-20, 20])                     // screws, if not clamped
            translate([x, y, z0 - 1]) cylinder(d = 4.5, h = base_t + 2);
    }
}

module collar() { difference() { cylinder(d = collar_d, h = gap + ring_w - brg_w); translate([0, 0, -1]) cylinder(d = m3, h = 50); } }

// ---- parts and assembly -----------------------------------------------------------------
module drone_ghost() {
    %for (a = [45, 135, 225, 315]) at(a, 149 / 2) translate([0, 0, 8]) cylinder(r = 38, h = 1); // prop discs
    %translate([-20, -20, -drop]) cube([40, 40, 20]);
}

if (part == "assembly") {
    color("SteelBlue") base();
    color("Orange") rotate([90, 0, 0]) outer_ring();
    color("Gold") mid_ring();
    color("Tomato") holder();
    drone_ghost();
} else if (part == "outer_ring_pivot") {
    outer_ring(-45, 45);                        // roll bearing; print 2
} else if (part == "outer_ring_top") {
    outer_ring(45, 135);
} else if (part == "outer_ring_bottom") {
    outer_ring(225, 315);                       // with the yaw block
} else if (part == "mid_ring_pin") {
    mid_ring(-45, 45);                          // roll bolt and nut; print 2
} else if (part == "mid_ring_bearing") {
    mid_ring(45, 135);                          // pitch bearing; print 2
} else if (part == "holder") {
    holder();
} else if (part == "base") {
    base();
} else if (part == "outer_splice") {
    splice(outer_r_in, outer_r_out);            // print 8: both faces of 4 joints
} else if (part == "mid_splice") {
    splice(mid_r_in, mid_r_out);                // print 8
} else if (part == "collar") {
    collar();
}
