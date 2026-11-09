// Three-axis test gimbal for the Angel30 (3", 149 mm wheelbase), after the CircuitDigest
// mini-drone rig, redrawn larger and stiffer. Every size is a parameter below.
//
// Axes meet at the origin: yaw about Z (outer ring on the foot), roll about X (mid ring in
// the outer ring), pitch about Y (drone holder in the mid ring). The drone's centre of mass
// must sit at the origin, or the gimbal tips on its own.
//
// Export one part:  openscad -D 'part="mid_ring_bearing"' -o out.stl rig.scad
// See it whole:     open in OpenSCAD and press F5 (part = "assembly").

// Pick a view in Window > Customizer, or edit the line below.
part = "assembly"; // [assembly, print_all, outer_ring_pivot, outer_ring_top, outer_ring_bottom, mid_ring_pin, mid_ring_bearing, holder, base, yaw_cap, outer_splice, mid_splice, collar_roll, collar_roll_short, collar_roll_long, collar_pitch, collar_pitch_short, collar_pitch_long, shim, yaw_spacer, spacer_5, spacer_2, spacer_1, fit_test, fit_623, pivot_test, single_assembly, single_tower, single_tower_mirror, single_holder]
                   

// ---- the drone --------------------------------------------------------------------------
prop_reach   = 230 / 2;           // centre to prop tip: the owner measured ~230 mm tip to tip
balance_shift = 10;               // how far the drone may slide fore or aft to balance pitch
drone_clear  = 8 + balance_shift; // prop tip to the mid ring, 8 mm left at the full shift
drop         = 35;                // holder plate top below the pitch axis: deeper than the
                                  // drone's CoM can sit above its frame bottom; spacers under
                                  // the frame bring the CoM up onto the axis

// ---- hardware, from the standards and the bearing catalogue -----------------------------
// 623 (3 x 10 x 4): inner ring 4.8 across, abutment 4.2-5.1 - wider than 5.1 touches the
// seal, which is fixed to the outer ring. 608 (8 x 22 x 7): abutment 10-10.5.
// DIN 7985 M3 head 6.0 x 2.4; DIN 934 nut M3 5.5 AF x 2.4, M8 13 AF x 6.5; DIN 912 M8 head
// 13 x 8. Fit values from fit_test on the friend's Ender 3 SE in PETG, 2026-10-26.
brg_d        = 10.2;  brg_w = 4;      // 623 seat: a press fit
brg_pass     = 8.0;                   // past the seat: holds the outer race, clears the collar
inner_touch  = 4.8;                   // what may touch a 623 inner ring
m3           = 3.4;                   // M3 clearance hole
m3_nut       = 5.8;   m3_nut_h = 3;   // M3 nut trap, across flats
m3_head_h    = 2.4;
yaw_d        = 22.2;  yaw_w = 7;      // 608 seat
yaw_pass     = 17;                    // under the 608: holds the outer race, passes the spacer
yaw_touch    = 10.2;                  // what may touch the 608 inner ring
m8           = 8.3;   m8_nut = 13.2;  m8_nut_h = 6.5;
m8_len       = 30;
tie          = 4;                     // zip-tie holes for locking an axis

// Pivot stack, outside in: M3 head, shim, bearing inner race, collar, inner member, nut.
shim_h       = 2.0;                   // 1.2 flange + 0.8 step
collar_main  = 6.5;                   // the collar's body; steps to inner_touch at the bearing
step_h       = 0.8;
yaw_spacer_h = 3.5;                   // 1.5 flange + 2.0 step: the step passes the 608 cap
yaw_cap_t    = 2;                     // ring over the 608's outer race: thrust lifts it otherwise
small_bore   = 3.2;                   // M3 bore of the small printed shims and collars: more wall

// ---- rings ------------------------------------------------------------------------------
ring_w       = 12;   // radial width
ring_t       = 18;   // axial thickness: the same as the bosses, so every quarter lies flat
pivot_gap    = 3;    // between nested parts at a pivot
ring_gap     = 8;    // mid ring to outer ring elsewhere: the pitch heads sweep through it
segments     = 4;    // pieces per ring, joined at 45 deg + k * 90 deg; the part list assumes 4

mid_r_in     = prop_reach + drone_clear;   // 133
mid_r_out    = mid_r_in + ring_w;          // 145
outer_r_in   = mid_r_out + ring_gap;       // 153
outer_r_out  = outer_r_in + ring_w;        // 165
holder_r     = mid_r_in - pivot_gap;       // holder end faces, 130

boss_l       = 22;    // boss length along the ring
boss_t       = ring_t; // ~4 mm of wall either side of a 623 seat; never thicker than the ring
splice_deg   = 24;    // splice plate span, centred on a joint
splice_t     = 4;

// ---- foot -------------------------------------------------------------------------------
yaw_block_h  = 8;                                  // below the outer ring
yaw_top      = -(outer_r_out + yaw_block_h);       // block bottom
post_top     = yaw_top - yaw_spacer_h;             // 608 top face; the spacer fills the gap
base_t       = 8;
post_h       = 30;                                 // seat, lip, spacer and head; cap nuts; yaw-lock holes
post_d       = 44;                                 // wide enough for the cap screws and their nuts
foot         = [155, 60];                          // clamped to a table edge, or screwed down
foot_x0      = -40;                                // the post sits at x = 0, the foot runs to +x

// M8 from below: head, spacer, 608, spacer, block, nut. The nut sits where the bolt ends.
m8_end_r     = -(post_top - yaw_w - yaw_spacer_h) - m8_len;   // radius of the bolt tip
assert(m8_end_r >= outer_r_in, "the M8 would poke out of the yaw block into the ring");

$fn = 64;

// ---- helpers ----------------------------------------------------------------------------
module hex(af, h) { cylinder(d = af / cos(30), h = h, $fn = 6); }
// A horizontal press-fit seat. A round hole's top sags when printed and pinches the bearing;
// a 45° point on top prints without bridging. Along +z like a cylinder, point towards -x,
// which rotate([0, 90, 0]) turns up.
module tear(d, h) { linear_extrude(h) hull() { circle(d = d); translate([-d / 2 * sqrt(2), 0]) square(0.01, center = true); } }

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
    at(a, r_out - brg_w) rotate([0, 90, 0]) tear(brg_d, brg_w + 1);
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

function splice_offsets() = [-splice_deg / 2 + 4, -4, 4, splice_deg / 2 - 4];

module splice_holes(r_in, r_out, a) {
    for (d = splice_offsets()) at(a + d, (r_in + r_out) / 2) translate([0, 0, -50]) cylinder(d = m3, h = 100);
}

function joints() = [for (k = [0 : segments - 1]) 45 + k * 360 / segments];

// ---- rings ------------------------------------------------------------------------------
// bearing_at / pin_at: boss angles. boss_in: how far the bearing bosses reach inside r_in,
// so a pivot keeps pivot_gap where the rings are ring_gap apart.
module ring(r_in, r_out, a0, a1, bearing_at, pin_at, boss_in = 0) {
    difference() {
        union() {
            arc(r_in, r_out, ring_t, a0, a1);
            for (a = bearing_at) if (a >= a0 && a <= a1) boss_block(a, r_in - boss_in, r_out);
            for (a = pin_at) if (a >= a0 && a <= a1) boss_block(a, r_in, r_out);
            children(0);
        }
        for (a = bearing_at) bearing_cut(a, r_in - boss_in, r_out);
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
        ring(outer_r_in, outer_r_out, a0, a1, [0, 180], [], ring_gap - pivot_gap) {
            if (a0 <= 270 && a1 >= 270)
                at(270, outer_r_in) translate([0, -17, -ring_t / 2]) cube([outer_r_out - outer_r_in + yaw_block_h, 34, ring_t]);
        }
        if (a0 <= 270 && a1 >= 270) {
            at(270, outer_r_in - 1) rotate([0, 90, 0]) cylinder(d = m8, h = 40);
            // the nut drops in from inside the ring and rests where the bolt ends
            // flats towards the faces: (18 - 13.4) / 2 = 2.3 mm of wall each side
            at(270, outer_r_in - 0.01) rotate([0, 90, 0]) rotate([0, 0, 30]) hex(m8_nut, m8_end_r + m8_nut_h + 0.2 - outer_r_in);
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
holder_plate = [44, 80, 8];   // narrow in X for a 220 mm bed; as thick as the arms, so both the
                              // top (the frame sits flat) and the bottom (the print bed) are flush
// Two 25 mm Velcro straps, crossing: one runs along Y through the pair at y = +-24, the other
// along X through the pair at x = +-17.
module strap_slots() {
    for (y = [-24, 24]) translate([-13.5, y - 2, -50]) cube([27, 4, 100]);
    for (x = [-17, 17]) translate([x - 2, -13.5, -50]) cube([4, 27, 100]);
}

// Under the frame, as many as it takes to put the CoM on the pitch axis.
module spacer(t) {
    difference() {
        translate([-holder_plate[0] / 2, -holder_plate[1] / 2, 0]) cube([holder_plate[0], holder_plate[1], t]);
        strap_slots();
    }
}
// End blocks on the pitch axis; an arm under each drops to a plate the frame straps onto.
// Near the ends the mid ring passes only ~28 mm from the pitch axis, so everything below
// the axis stays inboard of blk_y0 + 12; the end blocks reach out alone, and their nuts
// drop in from the top through a slot.
module holder() {
    plate = holder_plate;
    end_r0 = holder_r - ring_w;
    blk_y0 = holder_r - 29;
    end_w = 32;            // end blocks: narrow enough that the holder fits 220 mm diagonally
    arm_z = -drop - plate[2];   // plate bottom
    rib_z = arm_z;
    difference() {
        union() {
            translate([-plate[0] / 2, -plate[1] / 2, arm_z]) cube(plate);
            for (m = [0, 1]) mirror([0, m, 0]) {
                translate([-6, 0, rib_z]) cube([12, blk_y0 + 12, 8]);                        // arm
                translate([-end_w / 2, blk_y0, rib_z]) cube([end_w, 12, 8]);                   // crossbar
                translate([-end_w / 2, blk_y0, rib_z]) cube([end_w, 12, -rib_z - boss_t / 2]); // riser
                translate([-end_w / 2, blk_y0, -boss_t / 2]) cube([end_w, holder_r - blk_y0, boss_t]); // end block
                // 55 deg wedge under the end block's overhang, steeper than a slicer's 45 deg
                // support threshold; it stays well inside the mid ring's sweep (checked)
                hull() {
                    translate([-end_w / 2, blk_y0 + 12 - 0.01, -boss_t / 2 - (holder_r - blk_y0 - 12) * tan(55)]) cube([end_w, 0.01, (holder_r - blk_y0 - 12) * tan(55)]);
                    translate([-end_w / 2, holder_r - 0.01, -boss_t / 2 - 0.01]) cube([end_w, 0.01, 0.01]);
                }
            }
        }
        for (m = [0, 1]) mirror([0, m, 0]) {
            translate([0, blk_y0 - 1, 0]) rotate([-90, 0, 0]) cylinder(d = m3, h = 50);    // bolt
            // nut slot: the nut stands on a corner (5.5 AF is 6.35 across corners), so the floor
            // sits half that below the bolt and the nut lands centred on it
            translate([-m3_nut / 2, end_r0 - m3_nut_h, -5.5 / cos(30) / 2 - 0.05]) cube([m3_nut, m3_nut_h, 20]);
            for (x = [-11, 11]) translate([x, end_r0 + ring_w / 2, -50]) cylinder(d = tie, h = 100);
        }
        strap_slots();
    }
}

// ---- foot -------------------------------------------------------------------------------
// The 608 post on a strip that a clamp holds to the table edge. The lip under the seat takes
// the weight; yaw_cap, screwed on top, takes the thrust, which otherwise lifts the bearing out.
cap_screw_r  = 17;
cap_screw_a  = [90, 210, 330];
module base() {
    z0 = post_top - post_h - base_t;
    difference() {
        union() {
            translate([foot_x0, -foot[1] / 2, z0]) cube([foot[0], foot[1], base_t]);
            translate([0, 0, post_top - post_h]) cylinder(d = post_d, h = post_h);
            hull() {                                                   // rib from the post along the strip
                translate([0, -4, post_top - 6]) cube([1, 8, 1]);
                translate([0, -4, z0]) cube([75, 8, base_t]);
            }
        }
        translate([0, 0, post_top - yaw_w]) cylinder(d = yaw_d, h = yaw_w + 1);    // 608 seat
        translate([0, 0, z0 - 1]) cylinder(d = yaw_pass, h = post_h + base_t);     // spacer and head
        for (a = cap_screw_a) rotate([0, 0, a]) {
            translate([cap_screw_r, 0, post_top - 24]) cylinder(d = m3, h = 25);       // cap screw, M3 x 25
            // nut slides in from the side, 18 mm down: cap 2 + 18 + nut 2.4 fits an M3 x 25
            translate([cap_screw_r - m3_nut / cos(30) / 2, -m3_nut / 2, post_top - 18 - m3_nut_h]) cube([20, m3_nut, m3_nut_h]);
        }
        for (s = [-1, 1]) translate([s * 19, -25, post_top - 26]) rotate([-90, 0, 0]) cylinder(d = tie, h = 50); // yaw lock
        for (p = [[foot_x0 + 8, -20], [foot_x0 + 8, 20], [foot_x0 + foot[0] - 10, -20], [foot_x0 + foot[0] - 10, 20]])
            translate([p[0], p[1], z0 - 1]) cylinder(d = 4.5, h = base_t + 2);         // screws, if not clamped
    }
}

module yaw_cap() {
    difference() {
        cylinder(d = post_d, h = yaw_cap_t);
        translate([0, 0, -1]) cylinder(d = 19, h = yaw_cap_t + 2);   // over the outer race only (D2 19.2)
        for (a = cap_screw_a) rotate([0, 0, a]) translate([cap_screw_r, 0, -1]) cylinder(d = m3, h = yaw_cap_t + 2);
    }
}

// ---- small parts ------------------------------------------------------------------------
// Collar: from the inner member to the bearing's inner race, stepped down to inner_touch
// for the last step_h so it never reaches the seal.
// marks: grooves down the side, since 0.3 mm in length can't be seen: none nominal, 1 short, 2 long.
module collar(len, marks = 0) {
    difference() {
        union() {
            cylinder(d = collar_main, h = len - step_h);
            cylinder(d = inner_touch, h = len);
        }
        translate([0, 0, -1]) cylinder(d = small_bore, h = len + 2);
        for (i = [0 : marks - 1]) rotate([0, 0, i * 40]) translate([collar_main / 2, 0, -1]) cylinder(d = 1.2, h = len - step_h + 1, $fn = 16);
    }
}
collar_roll_len  = ring_gap + ring_w - brg_w;   // mid ring face to the roll bearing: 16
collar_pitch_len = pivot_gap + ring_w - brg_w;  // holder end to the pitch bearing: 11
// Each pivot is clamped from both sides, so print shrinkage shows up as play or as a bearing
// squeezed sideways. Print the nominal collars plus a set 0.3 shorter and 0.3 longer, and fit
// whichever pair turns freely with no play.
collar_adj   = 0.3;

// Shim under the M3 head: a flange for the head, a step that touches the inner race only.
module shim() {
    difference() {
        union() { cylinder(d = 7, h = shim_h - step_h); cylinder(d = inner_touch, h = shim_h); }
        translate([0, 0, -1]) cylinder(d = small_bore, h = shim_h + 2);
    }
}

// One each side of the 608: the flange on the head or the block, the step on the inner race.
module yaw_spacer() {
    difference() {
        union() { cylinder(d = 15, h = 1.5); cylinder(d = yaw_touch, h = yaw_spacer_h); }
        translate([0, 0, -1]) cylinder(d = 8.3, h = yaw_spacer_h + 2);
    }
}

// Print first: every press fit and clearance in 0.1 mm steps, to set brg_d, yaw_d, m3,
// m3_nut, m8, m8_nut for the printer at hand. Columns 0-3 go up by 0.1. The ring holes print
// lying down, so these do too - a horizontal hole comes out smaller than a vertical one; the
// 608 seat prints standing up in the post, so its row stands up as well.
fit_rows = [  // label, kind, first size, bar height (as the real part around it), depth
    ["623", "seat", 9.9,  ring_t, 8],      // 623 seat, then the brg_pass hole, as in a boss
    ["N3",  "hex",  5.6,  14,     6],      // M3 nut trap, flats up and down as in a ring
    ["M3",  "hole", 3.2,  10,     6],
    ["N8",  "hex",  13.1, ring_t, 10],     // M8 nut trap, as in the yaw block
    ["M8",  "hole", 8.3,  14,     6],
];
function fit_y(r) = r == 0 ? 0 : fit_y(r - 1) + fit_rows[r - 1][4] + 4;
module fit_test() {
    pitch = 15; x0 = 14; w = x0 + 4 * pitch;
    for (r = [0 : len(fit_rows) - 1]) {
        f = fit_rows[r]; h = f[3]; dep = f[4];
        translate([0, fit_y(r), 0]) difference() {
            cube([w, dep, h]);
            for (i = [0 : 3]) {
                x = x0 + i * pitch; d = f[2] + i * 0.1;
                if (f[1] == "seat") {
                    translate([x, -1, h / 2]) rotate([-90, 0, 0]) cylinder(d = d, h = brg_w + 1);
                    translate([x, -1, h / 2]) rotate([-90, 0, 0]) cylinder(d = brg_pass, h = dep + 2);
                }
                if (f[1] == "hole") translate([x, -1, h / 2]) rotate([-90, 0, 0]) cylinder(d = d, h = dep + 2);
                if (f[1] == "hex") {
                    translate([x, -1, h / 2]) rotate([-90, 0, 0]) rotate([0, 0, 30]) hex(d, (d < 10 ? m3_nut_h : m8_nut_h) + 1);
                    translate([x, -1, h / 2]) rotate([-90, 0, 0]) cylinder(d = d < 10 ? m3 : m8, h = dep + 2);
                }
                translate([x - 1.5, dep / 2 - 2, h - 0.6]) linear_extrude(1) text(str(i), size = 4);
            }
            translate([1.5, dep / 2 - 2, h - 0.6]) linear_extrude(1) text(f[0], size = 3.5);
        }
    }
    // 608 seats 22.0, 22.1, 22.2, standing, each with the yaw_pass lip under it
    translate([0, fit_y(len(fit_rows)), 0]) difference() {
        cube([3 * 26 + 4, 30, yaw_w + 2]);
        for (i = [0 : 2]) {
            translate([15 + i * 26, 15, 2]) cylinder(d = 22.0 + i * 0.1, h = yaw_w + 1);
            translate([15 + i * 26, 15, -1]) cylinder(d = yaw_pass, h = 10);
            translate([15 + i * 26 - 1.5, 1, yaw_w + 1.4]) linear_extrude(1) text(str(i), size = 3.5);
        }
    }
}

// One real pivot to assemble before printing the rings: an outer block with the 623 seat,
// an inner block with the nut trap, pivot_gap apart. Stack: M3 x 35 (or shorter), shim,
// bearing, collar_pitch, inner block, nut. Tight, it should spin freely without play.
module pivot_test() {
    blk = [ring_w, boss_l, boss_t];      // radial x tangential x axial, as on the rings
    // outer member: seat open at its outer face (x = 2 * ring_w + pivot_gap)
    difference() {
        translate([ring_w + pivot_gap, 0, 0]) cube(blk);
        translate([ring_w + pivot_gap - 1, boss_l / 2, boss_t / 2]) rotate([0, 90, 0]) cylinder(d = brg_pass, h = ring_w + 2);
        translate([2 * ring_w + pivot_gap - brg_w, boss_l / 2, boss_t / 2]) rotate([0, 90, 0]) tear(brg_d, brg_w + 1);
    }
    // inner member: the nut trap on its inner face (x = 0)
    difference() {
        cube(blk);
        translate([-1, boss_l / 2, boss_t / 2]) rotate([0, 90, 0]) cylinder(d = m3, h = ring_w + 2);
        translate([-0.01, boss_l / 2, boss_t / 2]) rotate([0, 90, 0]) rotate([0, 0, 30]) hex(m3_nut, m3_nut_h);
    }
}

// fit_test's round 623 seats were all too tight, even with the sag cut away from 10.1.
// Teardrop seats, as now on the rings, from 10.2 up.
module fit_623() {
    pitch = 15; n = 5; dep = 8; h = ring_t; w = 6 + n * pitch;
    difference() {
        cube([w, dep, h]);
        for (i = [0 : n - 1]) {
            x = 6 + pitch / 2 + i * pitch; d = 10.2 + i * 0.1;
            translate([x, -1, h / 2]) rotate([-90, 0, 0]) rotate([0, 0, 90]) tear(d, brg_w + 1);
            translate([x, -1, h / 2]) rotate([-90, 0, 0]) cylinder(d = brg_pass, h = dep + 2);
            translate([x - 5, 1, h - 0.6]) linear_extrude(1) text(str(d), size = 3);
        }
    }
}

// ---- single-axis rig ----------------------------------------------------------------------
// The simple variant: the drone on one axis between two towers, nothing larger than the bed and
// every part printed flat. It turns about Y, so a prop disc (r 40.5 on a motor 52.7 out in x and
// y) never passes |y| = 93, nor 93.5 from the axis in x-z; the towers stand outside the first. The pivots
// are the gimbal's, already proven by pivot_test: tower = outer block, holder ear = inner block.
s_tower_y = 100;                // tower inner face
s_ear_y   = s_tower_y - pivot_gap;
s_axis_h  = 115;                // table to axis: 21 mm under the props' 93.5 sweep, 16 over the feet
s_post_w  = 30;                 // tower width across the axis; also how high it prints
s_foot    = [75, 80, 8];        // x (from the post's far edge), y, thickness: a 45 mm wing for the clamp's 40 x 30 pad
s_pocket  = [42, 3];           // clamp pad socket in the wing: 42 square takes the 40 x 30 pad either way, 3 deep
s_ear     = [20, 12];           // holder ear width (x) and thickness (y): narrow, 13 mm from the props

// One tower, drawn for y > 0; the other is the same part turned round. Each foot is clamped to the
// table edge on its wing, right beside the post and outboard of |y| 93 where no prop reaches, or screwed to a board.
module single_tower() {
    y0 = s_tower_y; y1 = y0 + ring_w; z0 = -s_axis_h; x0 = -s_post_w / 2;
    fy0 = (y0 + y1) / 2 - s_foot[1] / 2;
    difference() {
        union() {
            translate([x0, y0, z0]) cube([s_post_w, ring_w, s_axis_h + 15]);                  // post
            translate([x0, fy0, z0]) cube([s_foot[0], s_foot[1], s_foot[2]]);                  // foot
            for (m = [0, 1]) translate([0, (y0 + y1) / 2, 0]) mirror([0, m, 0]) translate([0, -(y0 + y1) / 2, 0])
                hull() {                                                                       // brace
                    translate([x0, y1 - 0.01, z0]) cube([s_post_w, 0.01, 60]);
                    translate([x0, fy0 + s_foot[1] - 14, z0]) cube([s_post_w, 0.01, s_foot[2]]);   // stops short: room for a screw
                }
        }
        translate([0, y0 - 1, 0]) rotate([-90, 0, 0]) cylinder(d = brg_pass, h = ring_w + 2);
        // the seat's point towards +x, which is up as the tower prints on its side
        translate([0, y1 - brg_w, 0]) rotate([-90, 0, 0]) rotate([0, 0, 180]) tear(brg_d, brg_w + 1);
        // the clamp's pad slides in from the table edge; outboard of |y| 93, and the table carries it from below
        translate([s_post_w / 2, s_tower_y, z0 + s_foot[2] - s_pocket[1]]) cube([s_foot[0], s_pocket[0], s_pocket[1] + 1]);
        // wood screws, clear of the post and braces and not under the holder arms, which block x = 0 inboard
        for (p = [[0, s_foot[1] - 7], [32, 7], [32, s_foot[1] / 2], [32, s_foot[1] - 7]])
            translate([p[0], fy0 + p[1], z0 - 1]) cylinder(d = 4.5, h = s_foot[2] + 2);
    }
}

// Plate under the frame, an arm each way to an ear on the axis. Prints as drawn, plate down.
module single_holder() {
    plate = holder_plate; z0 = -drop - plate[2];
    difference() {
        union() {
            translate([-plate[0] / 2, -plate[1] / 2, z0]) cube(plate);
            translate([-8, -s_ear_y, z0]) cube([16, 2 * s_ear_y, plate[2]]);                    // arms
            // 12 deep past the frame's body, where only its diagonal arms are: 3x as stiff against thrust
            for (m = [0, 1]) mirror([0, m, 0]) translate([-8, 44, z0]) cube([16, s_ear_y - 44, 12]);
            for (m = [0, 1]) mirror([0, m, 0]) translate([-s_ear[0] / 2, s_ear_y - s_ear[1], z0]) cube([s_ear[0], s_ear[1], -z0 + 13]);
        }
        for (m = [0, 1]) mirror([0, m, 0]) {
            translate([0, s_ear_y - s_ear[1] - 1, 0]) rotate([-90, 0, 0]) cylinder(d = m3, h = s_ear[1] + 2);
            translate([0, s_ear_y - s_ear[1] - 0.01, 0]) rotate([-90, 0, 0]) hex(m3_nut, m3_nut_h);   // nut, inner face
        }
        strap_slots();
    }
}

// A stand-in F-clamp for the picture: pad 40 x 30 x 10 and the jaw over it, as measured
module s_clamp() {
    ex = s_foot[0] - s_post_w / 2; y = s_tower_y + s_pocket[0] / 2; z = -s_axis_h + s_foot[2] - s_pocket[1];
    translate([s_post_w / 2 + 2, y - 15, z]) cube([40, 30, 10]);                           // pad
    translate([s_post_w / 2 + 2, y - 8, z + 10]) cube([ex - s_post_w / 2 + 28, 16, 15]);  // jaw
    translate([ex + 22, y - 8, z - 90]) cube([8, 16, 115]);                               // bar
    translate([s_post_w / 2 + 2, y - 8, z - s_foot[2] - 18 - 18]) cube([ex - s_post_w / 2 + 28, 16, 14]); // lower jaw
}

module single_assembly() {
    // mirrored, not turned round: both wings face the table edge
    color("SteelBlue") for (m = [0, 1]) mirror([0, m, 0]) single_tower();
    color("Tomato") single_holder();
    color("DimGray") for (a = [0, 180]) rotate([0, 0, a]) translate([0, s_tower_y + ring_w, 0]) rotate([-90, 0, 0]) cylinder(d = 7, h = shim_h + m3_head_h);
    %translate([s_foot[0] - s_post_w / 2 - 400, -300, -s_axis_h - 18]) cube([400, 600, 18]);   // the table, edge at the feet's ends
    %for (m = [0, 1]) mirror([0, m, 0]) s_clamp();
    drone_ghost();
}

// ---- hardware, for the collision check and the picture ----------------------------------
// Bolt heads with their shims, nuts with the bolt tips past them: everything that moves.
module splice_hw(r_in, r_out) {
    for (j = joints(), d = splice_offsets(), s = [-1, 1])
        at(j + d, (r_in + r_out) / 2) translate([0, 0, s > 0 ? ring_t / 2 + splice_t : -ring_t / 2 - splice_t - 5])
            cylinder(d = 6.5, h = 5);
}
module mid_hw() {
    for (a = [90, 270]) at(a, mid_r_out) rotate([0, 90, 0]) cylinder(d = 7, h = shim_h + m3_head_h);  // pitch heads
    splice_hw(mid_r_in, mid_r_out);
}
module outer_hw() {
    for (a = [0, 180]) at(a, outer_r_out) rotate([0, 90, 0]) cylinder(d = 7, h = shim_h + m3_head_h); // roll heads
    splice_hw(outer_r_in, outer_r_out);
}

// Splice plates in place: one on each face of every joint.
module splices_at_joints(r_in, r_out) {
    for (j = joints(), s = [-1, 1])
        rotate([0, 0, j]) translate([0, 0, s * (ring_t + splice_t) / 2]) splice(r_in, r_out);
}

// ---- parts and assembly -----------------------------------------------------------------
module drone_ghost() {
    %for (a = [45, 135, 225, 315]) at(a, 149 / 2) translate([0, 0, 8]) cylinder(r = prop_reach - 149 / 2, h = 1); // prop discs
    %translate([-20, -20, -drop]) cube([40, 40, 20]);
    %translate([-35, -20, -drop + 20]) cube([70, 40, 40]);   // battery, on top
}

// Puts a ring part's flat face on z = 0.
module on_bed() { translate([0, 0, ring_t / 2]) children(); }

// Everything to print, as it lies on the bed, as many as are needed, labelled.
module label(txt) { color("Black") translate([0, -14, 0]) linear_extrude(1) text(txt, size = 7); }

// A ring segment turned so it arches up along +Y, its inner edge's ends at y = 0.
module seg_flat(a0, a1, r_in) {
    translate([0, -r_in * cos((a1 - a0) / 2), 0]) rotate([0, 0, 90 - (a0 + a1) / 2]) children();
}

module print_all() {
    // outer ring: 2 pivot quarters, the top, the bottom
    for (i = [0 : 1]) translate([125 + i * 250, 0, 0]) {
        seg_flat(-45, 45, outer_r_in) outer_ring(-45, 45); label("outer_ring_pivot");
    }
    translate([625, 0, 0]) { seg_flat(45, 135, outer_r_in) outer_ring(45, 135); label("outer_ring_top"); }
    translate([875, 0, 0]) { seg_flat(225, 315, outer_r_in) outer_ring(225, 315); label("outer_ring_bottom"); }
    // mid ring: 2 roll-pin quarters, 2 pitch-bearing quarters
    for (i = [0 : 3]) translate([110 + i * 230, 110, 0]) {
        if (i < 2) { seg_flat(-45, 45, mid_r_in) mid_ring(-45, 45); label("mid_ring_pin"); }
        else       { seg_flat(45, 135, mid_r_in) mid_ring(45, 135); label("mid_ring_bearing"); }
    }
    // holder (lying along X), the foot, the spacers
    translate([140, 220, 43]) { rotate([0, 0, 90]) holder(); translate([-130, 0, -43]) label("holder"); }
    translate([340, 230, -(post_top - post_h - base_t)]) { base(); translate([-25, -30, post_top - post_h - base_t]) label("base (foot)"); }
    for (i = [0 : 3]) translate([540 + i * 55, 250, 0]) { spacer(5); if (i == 0) translate([-22, -40, 0]) label("spacer_5 x4"); }
    for (i = [0 : 2]) translate([770 + i * 55, 250, 0]) { spacer(2); if (i == 0) translate([-22, -40, 0]) label("spacer_2 x3"); }
    for (i = [0 : 1]) translate([935 + i * 55, 250, 0]) { spacer(1); if (i == 0) translate([-22, -40, 0]) label("spacer_1 x2"); }
    translate([470, 200, 0]) { yaw_cap(); translate([-20, -26, 0]) label("yaw_cap"); }
    // splices, small parts, the tests
    for (i = [0 : 7]) translate([20 + i * 22, 330, 0]) translate([-(outer_r_in + outer_r_out) / 2, 30, 0]) splice(outer_r_in, outer_r_out);
    translate([20, 330, 0]) translate([0, -32, 0]) label("outer_splice x8");
    for (i = [0 : 7]) translate([210 + i * 22, 330, 0]) translate([-(mid_r_in + mid_r_out) / 2, 30, 0]) splice(mid_r_in, mid_r_out);
    translate([210, 330, 0]) translate([0, -32, 0]) label("mid_splice x8");
    for (i = [0 : 5]) translate([400 + i * 10, 320, 0]) collar(collar_roll_len + [-1, -1, 0, 0, 1, 1][i] * collar_adj, [1, 1, 0, 0, 2, 2][i]);
    for (i = [0 : 5]) translate([400 + i * 10, 335, 0]) collar(collar_pitch_len + [-1, -1, 0, 0, 1, 1][i] * collar_adj, [1, 1, 0, 0, 2, 2][i]);
    translate([400, 320, 0]) label("collars x12");
    for (i = [0 : 5]) translate([470 + i * 11, 320, 0]) shim();
    translate([470, 320, 0]) label("shim x6");
    for (i = [0 : 1]) translate([550 + i * 20, 320, 0]) yaw_spacer();
    translate([545, 320, 0]) label("yaw_spacer x2");
}

if (part == "print_all") {
    print_all();
} else if (part == "assembly") {
    color("SteelBlue") base();
    rotate([90, 0, 0]) {
        color("Orange") { outer_ring(); splices_at_joints(outer_r_in, outer_r_out); }
        color("DimGray") outer_hw();            // screw heads, nuts, screw tips
    }
    color("Gold") { mid_ring(); splices_at_joints(mid_r_in, mid_r_out); }
    color("DimGray") mid_hw();
    color("Tomato") holder();
    drone_ghost();
// Single parts are exported as they go on the bed: a quarter turned to run from 0 to 90
// deg fits a 165 mm square, and the holder lies corner to corner. Nothing to rotate in a slicer.
} else if (part == "outer_ring_pivot") {
    on_bed() rotate([0, 0, 45]) outer_ring(-45, 45);       // roll bearing; print 2
} else if (part == "outer_ring_top") {
    on_bed() rotate([0, 0, -45]) outer_ring(45, 135);
} else if (part == "outer_ring_bottom") {
    on_bed() rotate([0, 0, -225]) outer_ring(225, 315);    // with the yaw block
} else if (part == "mid_ring_pin") {
    on_bed() rotate([0, 0, 45]) mid_ring(-45, 45);         // roll bolt and nut; print 2
} else if (part == "mid_ring_bearing") {
    on_bed() rotate([0, 0, -45]) mid_ring(45, 135);        // pitch bearing; print 2
} else if (part == "holder") {
    translate([0, 0, drop + holder_plate[2]]) rotate([0, 0, 45]) holder();   // plate and arms on the bed
} else if (part == "base") {
    translate([0, 0, -(post_top - post_h - base_t)]) base();   // strip on the bed
} else if (part == "outer_splice") {
    translate([0, 0, splice_t / 2]) splice(outer_r_in, outer_r_out);   // print 8: both faces of 4 joints
} else if (part == "mid_splice") {
    translate([0, 0, splice_t / 2]) splice(mid_r_in, mid_r_out);       // print 8
} else if (part == "collar_roll") {
    collar(collar_roll_len);                    // print 2, step up
} else if (part == "collar_roll_short") {
    collar(collar_roll_len - collar_adj, 1);    // print 2, one groove
} else if (part == "collar_roll_long") {
    collar(collar_roll_len + collar_adj, 2);    // print 2, two grooves
} else if (part == "collar_pitch") {
    collar(collar_pitch_len);                   // print 2, step up
} else if (part == "collar_pitch_short") {
    collar(collar_pitch_len - collar_adj, 1);   // print 2, one groove
} else if (part == "collar_pitch_long") {
    collar(collar_pitch_len + collar_adj, 2);   // print 2, two grooves
} else if (part == "yaw_cap") {
    yaw_cap();                                  // print 1
} else if (part == "shim") {
    shim();                                     // print 4
} else if (part == "yaw_spacer") {
    yaw_spacer();                               // print 2
} else if (part == "spacer_5") {
    spacer(5);                                  // print 4
} else if (part == "spacer_2") {
    spacer(2);                                  // print 3
} else if (part == "spacer_1") {
    spacer(1);                                  // print 2: with these, any height 0-28 mm
} else if (part == "fit_test") {
    fit_test();
} else if (part == "fit_623") {
    fit_623();
} else if (part == "pivot_test") {
    pivot_test();                               // as drawn: holes horizontal, as on the rings
} else if (part == "single_assembly") {
    single_assembly();
} else if (part == "single_tower") {
    translate([0, 0, s_post_w / 2]) rotate([0, -90, 0]) translate([0, -s_tower_y, s_axis_h]) single_tower();   // on its side; print 1
} else if (part == "single_tower_mirror") {
    translate([0, 0, s_post_w / 2]) rotate([0, -90, 0]) translate([0, s_tower_y, s_axis_h]) mirror([0, 1, 0]) single_tower();   // the other one; print 1
} else if (part == "single_holder") {
    translate([0, 0, drop + holder_plate[2]]) single_holder();
}
