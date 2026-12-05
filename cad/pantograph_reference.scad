// PantographLab parametric OpenSCAD reference model.
// Units are millimetres. This file uses only OpenSCAD core primitives and no
// external libraries. The checked-in binary STLs are emitted by the Python
// generator; this reference is provided for inspection, modification, and
// optional rendering in OpenSCAD.

unit_mm = 30;
ratios = [2, 3, 4];
max_ratio = 4;
long_span = unit_mm * max_ratio;
adjustable_span = unit_mm * (max_ratio - 1);
short_span = unit_mm;

pin_nominal_d = 6.0;
pin_clearance_d = 0.30;
bore_d = pin_nominal_d + pin_clearance_d;
link_thickness = 4.0;
link_boss_r = 9.0;
min_wall = 2.4;
pin_flange_t = 2.4;
bed_x = 180;
bed_y = 180;

echo("PantographLab reference: indexed holes at 30 mm pitch");
echo("2x elbow/pen hole 60 mm; 3x hole 90 mm; 4x hole 120 mm");
echo("nominal bore diameter", bore_d);
echo("radial edge wall", link_boss_r - bore_d / 2);
echo("bed budget", bed_x, bed_y);

module capsule2d(span, radius) {
  hull() {
    circle(r=radius, $fn=48);
    translate([span, 0, 0]) circle(r=radius, $fn=48);
  }
}

module indexed_link(span, hole_positions, pip_targets = []) {
  difference() {
    linear_extrude(height=link_thickness, convexity=4)
      capsule2d(span, link_boss_r);
    for (x = hole_positions) {
      translate([x, 0, -0.05])
        cylinder(h=link_thickness + 0.1, d=bore_d, $fn=64);
    }
    for (target = pip_targets) {
      for (pip_index = [0:target[1] - 1]) {
        translate([target[0] - 6.0 - 5.0 * (target[1] - 1 - pip_index), 0, link_thickness - 0.7])
          cylinder(h=0.75, r=0.8, $fn=16);
      }
    }
  }
}

module rounded_rectangle2d(width, height, radius) {
  hull() {
    translate([radius, radius, 0]) circle(r=radius, $fn=32);
    translate([width - radius, radius, 0]) circle(r=radius, $fn=32);
    translate([width - radius, height - radius, 0]) circle(r=radius, $fn=32);
    translate([radius, height - radius, 0]) circle(r=radius, $fn=32);
  }
}

module anchor_foot(width=84, height=60, radius=8, thickness=5) {
  difference() {
    linear_extrude(height=thickness, convexity=4)
      rounded_rectangle2d(width, height, radius);
    translate([width / 2, height / 2, -0.05])
      cylinder(h=thickness + 0.1, d=bore_d, $fn=64);
  }
}

module slotted_pin(shaft_top=8.15) {
  z_slot = shaft_top - 4.0;
  z_top = shaft_top + 2.0;
  difference() {
    union() {
      cylinder(h=pin_flange_t, d=9.6, $fn=72);
      translate([0, 0, pin_flange_t])
        cylinder(h=max(0.1, z_slot - pin_flange_t), d=pin_nominal_d, $fn=72);
      translate([0, 0, z_slot])
        cylinder(h=shaft_top - 0.6 - z_slot, d=pin_nominal_d, $fn=72);
      translate([0, 0, shaft_top - 0.6])
        cylinder(h=0.25, d1=pin_nominal_d, d2=pin_nominal_d - 0.44, $fn=72);
      translate([0, 0, shaft_top - 0.35])
        cylinder(h=1.1, d=pin_nominal_d - 0.44, $fn=72);
      translate([0, 0, shaft_top + 0.75])
        cylinder(h=0.67, d1=pin_nominal_d - 0.44, d2=pin_nominal_d + 0.76, $fn=72);
      translate([0, 0, shaft_top + 1.42])
        cylinder(h=0.18, d1=pin_nominal_d + 0.76, d2=pin_nominal_d - 0.40, $fn=72);
      translate([0, 0, z_top - 0.4])
        cylinder(h=0.4, d1=pin_nominal_d - 0.40, d2=pin_nominal_d - 1.80, $fn=72);
    }
    translate([0, 0, z_slot - 0.8])
      cylinder(h=z_top - z_slot + 0.9, r=0.6, $fn=48);
    for (quadrant = [0:3]) {
      rotate([0, 0, quadrant * 90])
        translate([-0.2, -1.0, z_slot])
          cube([5.0, 2.0, z_top - z_slot + 0.2], center=false);
      rotate([0, 0, quadrant * 90 + 80])
        translate([-0.2, -1.0, z_slot])
          cube([5.0, 2.0, z_top - z_slot + 0.2], center=false);
    }
  }
}

module revolved_profile_z(points) {
  rotate([90, 0, 0])
    rotate_extrude(convexity=8, $fn=64)
      polygon(points=points);
}

function collet_profile(upper_r, pilot_len, height) = [
  [0.5, 0.0], [0.5, 2.0], [1.2, 2.0], [1.2, 4.0],
  [2.0, 4.0], [2.0, 6.0], [upper_r, 6.0], [upper_r, height],
  [8.0, height], [8.0, pilot_len + 5.5], [2.9, pilot_len], [2.9, 0.0]
];

module pencil_collet() {
  revolved_profile_z(collet_profile(3.9, 5.0, 18.0));
}

module stylus_collet() {
  revolved_profile_z(collet_profile(2.65, 9.0, 17.0));
}

module link_plate() {
  translate([12, 15, 0]) indexed_link(long_span, [0, 30, 60, 90, 120], [[60, 2], [90, 3], [120, 4]]);
  translate([12, 42, 0]) indexed_link(long_span, [0, 30, 60, 90, 120], [[60, 2], [90, 3], [120, 4]]);
  translate([12, 69, 0]) indexed_link(adjustable_span, [0, 30, 60, 90], [[30, 2], [60, 3], [90, 4]]);
  translate([12, 96, 0]) indexed_link(short_span, [0, 30]);
}

module pin_plate() {
  translate([10, 10, 0]) slotted_pin(9.15);
  translate([23, 10, 0]) slotted_pin(8.15);
  translate([36, 10, 0]) slotted_pin(8.15);
  translate([49, 10, 0]) slotted_pin(8.15);
  translate([62, 10, 0]) slotted_pin(8.15);
  translate([23, 24, 0]) slotted_pin(8.15);
}

module collet_plate() {
  translate([12, 12, 0]) pencil_collet();
  translate([34, 12, 0]) stylus_collet();
}

// Render one bed-fitting plate at a time. Override on the command line with,
// for example: -D 'part="pins"'. Valid values are links, anchor, pins, collets.
part = "links";

if (part == "links") {
  link_plate();
} else if (part == "anchor") {
  anchor_foot();
} else if (part == "pins") {
  pin_plate();
} else if (part == "collets") {
  collet_plate();
} else {
  echo("unknown part selector; expected links, anchor, pins, or collets", part);
}
