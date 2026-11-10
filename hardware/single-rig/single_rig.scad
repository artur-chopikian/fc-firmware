// Single-axis test stand for the Angel30 (3", 149 mm wheelbase): the drone turns about one axis
// between two towers clamped to a table edge. Every part is smaller than the bed and prints flat.
//
// It turns about Y, so a prop disc (r 40.5 on a motor 52.7 out in x and y) never passes |y| = 93,
// nor 93.5 from the axis in x-z; the towers stand outside the first. The pivot is the gimbal's,
// proven by pivot_test in ../rig: M3 x 35, shim, 623 in the tower, collar, holder ear, nut.
//
// Export one part:  openscad -D 'part="single_tower"' -o out.stl single_rig.scad
// See it whole:     open in OpenSCAD and press F5 (part = "assembly").

part = "assembly"; // [assembly, single_tower, single_tower_mirror, single_holder, collar_pitch, shim, spacer_5, spacer_2, spacer_1]

// ---- fit values: from fit_test on the friend's Ender 3 SE in PETG (../rig/rig.scad), except the seat
// Printed by a shop with no test piece first, so the seat errs loose: most printers make holes small,
// and a loose 623 takes a drop of glue, where one that won't go in means reprinting the tower.
brg_d        = 10.3;  brg_w = 4;      // 623 seat: 10.2 was a finger press there, 10.3 fell out
brg_pass     = 8.0;                   // past the seat: holds the outer race, clears the collar
inner_touch  = 4.8;                   // what may touch a 623 inner ring (abutment 4.2-5.1)
m3           = 3.4;                   // M3 clearance hole
m3_nut       = 5.8;   m3_nut_h = 3;   // M3 nut trap, across flats
m3_head_h    = 2.4;
small_bore   = 3.2;                   // M3 bore of the small printed shims and collars: more wall

// Pivot stack, outside in: M3 head, shim, bearing inner race, collar, holder ear, nut.
shim_h       = 2.0;                   // 1.2 flange + 0.8 step
collar_main  = 6.5;                   // the collar's body; steps to inner_touch at the bearing
step_h       = 0.8;
pivot_gap    = 3;                     // tower to holder ear
tower_t      = 12;                    // tower post thickness along the axis
collar_len   = pivot_gap + tower_t - brg_w;   // ear to the bearing's inner race: 11

// ---- the drone --------------------------------------------------------------------------
prop_reach   = 230 / 2;   // centre to prop tip, for the picture
drop         = 35;        // holder plate top below the axis; spacers bring the CoM up onto it
holder_plate = [44, 80, 8];

// ---- stand ------------------------------------------------------------------------------
tower_y  = 100;           // tower inner face
ear_y    = tower_y - pivot_gap;
axis_h   = 115;           // table to axis: 21 mm under the props' 93.5 sweep, 13 over the feet
post_w   = 30;            // tower width across the axis; also how high it prints
foot     = [75, 80, 8];   // x (from the post's far edge), y, thickness: a 45 mm wing for the clamp
pocket   = [42, 3];       // clamp pad socket: 42 square takes the 40 x 30 pad either way, 3 deep
ear      = [20, 12];      // holder ear width (x) and thickness (y): narrow, 13 mm from the props

$fn = 64;

module hex(af, h) { cylinder(d = af / cos(30), h = h, $fn = 6); }
// A horizontal press-fit seat: a round hole's top sags when printed and pinches the bearing, a
// 45° point on top prints without bridging. Along +z, point towards -x.
module tear(d, h) { linear_extrude(h) hull() { circle(d = d); translate([-d / 2 * sqrt(2), 0]) square(0.01, center = true); } }

// Two 25 mm Velcro straps, crossing: one along Y through y = ±24, the other along X through x = ±17.
module strap_slots() {
    for (y = [-24, 24]) translate([-13.5, y - 2, -50]) cube([27, 4, 100]);
    for (x = [-17, 17]) translate([x - 2, -13.5, -50]) cube([4, 27, 100]);
}

// One tower, drawn for y > 0; the other is its mirror image, so both wings face the table edge.
// The clamp holds the wing right beside the post, outboard of |y| 93 where no prop reaches.
module tower() {
    y0 = tower_y; y1 = y0 + tower_t; z0 = -axis_h; x0 = -post_w / 2;
    fy0 = (y0 + y1) / 2 - foot[1] / 2;
    difference() {
        union() {
            translate([x0, y0, z0]) cube([post_w, tower_t, axis_h + 15]);                     // post
            translate([x0, fy0, z0]) cube(foot);                                                // foot
            for (m = [0, 1]) translate([0, (y0 + y1) / 2, 0]) mirror([0, m, 0]) translate([0, -(y0 + y1) / 2, 0])
                hull() {                                                                        // brace
                    translate([x0, y1 - 0.01, z0]) cube([post_w, 0.01, 60]);
                    // stops short: inboard, a longer one would reach into the props' sweep
                    translate([x0, fy0 + foot[1] - 14, z0]) cube([post_w, 0.01, foot[2]]);
                }
        }
        translate([0, y0 - 1, 0]) rotate([-90, 0, 0]) cylinder(d = brg_pass, h = tower_t + 2);
        // the seat's point towards +x, which is up as the tower prints on its side
        translate([0, y1 - brg_w, 0]) rotate([-90, 0, 0]) rotate([0, 0, 180]) tear(brg_d, brg_w + 1);
        // the clamp's pad slides in from the table edge; the table carries it from below
        translate([post_w / 2, tower_y, z0 + foot[2] - pocket[1]]) cube([foot[0], pocket[0], pocket[1] + 1]);
    }
}

// Plate under the frame, an arm each way to an ear on the axis. Prints as drawn, plate down.
module holder() {
    plate = holder_plate; z0 = -drop - plate[2];
    difference() {
        union() {
            translate([-plate[0] / 2, -plate[1] / 2, z0]) cube(plate);
            translate([-8, -ear_y, z0]) cube([16, 2 * ear_y, plate[2]]);                        // arms
            // 12 deep past the frame's body, where only its diagonal arms are: 3x as stiff against thrust
            for (m = [0, 1]) mirror([0, m, 0]) translate([-8, 44, z0]) cube([16, ear_y - 44, 12]);
            for (m = [0, 1]) mirror([0, m, 0]) translate([-ear[0] / 2, ear_y - ear[1], z0]) cube([ear[0], ear[1], -z0 + 13]);
        }
        for (m = [0, 1]) mirror([0, m, 0]) {
            translate([0, ear_y - ear[1] - 1, 0]) rotate([-90, 0, 0]) cylinder(d = m3, h = ear[1] + 2);
            translate([0, ear_y - ear[1] - 0.01, 0]) rotate([-90, 0, 0]) hex(m3_nut, m3_nut_h);  // nut, inner face
        }
        strap_slots();
    }
}

// Ear to the bearing's inner race: the step touches the inner race only.
module collar() {
    difference() {
        union() { cylinder(d = collar_main, h = collar_len - step_h); cylinder(d = inner_touch, h = collar_len); }
        translate([0, 0, -1]) cylinder(d = small_bore, h = collar_len + 2);
    }
}

// Under the M3 head: a flange for the head, a step on the inner race only.
module shim() {
    difference() {
        union() { cylinder(d = 7, h = shim_h - step_h); cylinder(d = inner_touch, h = shim_h); }
        translate([0, 0, -1]) cylinder(d = small_bore, h = shim_h + 2);
    }
}

// Under the frame, as many as it takes to put the CoM on the axis.
module spacer(t) {
    difference() {
        translate([-holder_plate[0] / 2, -holder_plate[1] / 2, 0]) cube([holder_plate[0], holder_plate[1], t]);
        strap_slots();
    }
}

// ---- for the picture --------------------------------------------------------------------
// A stand-in F-clamp: pad 40 x 30 x 10 and the jaw over it, as measured
module clamp_ghost() {
    ex = foot[0] - post_w / 2; y = tower_y + pocket[0] / 2; z = -axis_h + foot[2] - pocket[1];
    translate([post_w / 2 + 2, y - 15, z]) cube([40, 30, 10]);                            // pad
    translate([post_w / 2 + 2, y - 8, z + 10]) cube([ex - post_w / 2 + 28, 16, 15]);      // jaw
    translate([ex + 22, y - 8, z - 90]) cube([8, 16, 115]);                               // bar
    translate([post_w / 2 + 2, y - 8, z - foot[2] - 36]) cube([ex - post_w / 2 + 28, 16, 14]);   // lower jaw
}

module drone_ghost() {
    %for (a = [45, 135, 225, 315]) rotate([0, 0, a]) translate([149 / 2, 0, 8]) cylinder(r = prop_reach - 149 / 2, h = 1);
    %translate([-20, -20, -drop]) cube([40, 40, 20]);
    %translate([-35, -20, -drop + 20]) cube([70, 40, 40]);   // battery, on top
}

module assembly() {
    color("SteelBlue") for (m = [0, 1]) mirror([0, m, 0]) tower();
    color("Tomato") holder();
    color("DimGray") for (a = [0, 180]) rotate([0, 0, a]) translate([0, tower_y + tower_t, 0]) rotate([-90, 0, 0]) cylinder(d = 7, h = shim_h + m3_head_h);
    %translate([foot[0] - post_w / 2 - 400, -300, -axis_h - 18]) cube([400, 600, 18]);   // the table, edge at the feet's ends
    %for (m = [0, 1]) mirror([0, m, 0]) clamp_ghost();
    drone_ghost();
}

if (part == "assembly") {
    assembly();
} else if (part == "single_tower") {
    translate([0, 0, post_w / 2]) rotate([0, -90, 0]) translate([0, -tower_y, axis_h]) tower();   // on its side; print 1
} else if (part == "single_tower_mirror") {
    translate([0, 0, post_w / 2]) rotate([0, -90, 0]) translate([0, tower_y, axis_h]) mirror([0, 1, 0]) tower();   // print 1
} else if (part == "single_holder") {
    translate([0, 0, drop + holder_plate[2]]) holder();   // print 1
} else if (part == "collar_pitch") {
    collar();                                             // print 2, 100 %, step up
} else if (part == "shim") {
    shim();                                               // print 4, 100 %
} else if (part == "spacer_5") {
    spacer(5);                                            // print 4
} else if (part == "spacer_2") {
    spacer(2);                                            // print 3
} else if (part == "spacer_1") {
    spacer(1);                                            // print 2: with these, any height 0-28 mm
}
