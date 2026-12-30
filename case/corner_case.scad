// Corner case for the HLK-LD2410C radar + Seeed XIAO ESP32-C6 (+ optional LDR)
//
// The case fits into a vertical room corner (two walls at 90 deg). Its front
// face is at 45 deg to both walls, so the radar looks along the bisector of
// the corner and its ~120 deg field of view covers the 90 deg of the room.
//
// Two printed parts:
//   body  - back walls, bottom and top. The USB-C opening and the 5 V cable
//           hole are both in the bottom. Print it with the open front on the
//           bed: the back walls then lean at 45 deg and need no supports.
//   front - front plate carrying the radar, the XIAO and the LDR, held by
//           3 screws (2 from below, 1 from above). Print it outer face down.
// Everything electronic sits on the front plate, so it comes out in one piece
// with the plate; only the 5 V cable goes through the body.
//
// Coordinates: the room corner is the z axis, the walls are the planes x = 0
// and y = 0, the front face is the plane x + y = D. "Plate frame" (used for
// all front features): u = across the front (mm from the centre line),
// v = height (= z), depth = distance behind the front face.
//
// Dimensions marked MEASURE are from datasheets / typical values: check them
// against your boards before printing.

part = "print";  // "assembly", "body", "front", "clamp", "print" (all, laid out for printing)

/* [Case] */
W = 80;         // width of the front face
H = 64;         // height
wall = 2;       // thickness of the back walls
cap = 4.5;      // thickness of bottom and top (room for the screw-head counterbores)
plate_t = 2;    // front plate thickness
fit = 0.25;     // clearance between front plate and body (per side)

/* [Radar: HLK-LD2410C] */
radar_w = 22;           // MEASURE: board width (along u); datasheet 22 x 16 mm
radar_h = 16;           // MEASURE: board height
radar_v = 41;           // height of the board centre
radar_window = 1.2;     // plate thickness left in front of the antennas
radar_rim = 2.5;        // height of the locating rim behind the plate

/* [XIAO ESP32-C6] */
xiao_w = 18;            // board width
xiao_len = 22.2;        // overall length including the USB-C socket (USB end down)
xiao_t = 3.5;           // overall thickness (PCB + parts)
xiao_pcb = 1.0;         // MEASURE: PCB thickness
xiao_standoff = 1.5;    // pad between plate and the XIAO's back (tape it here)
usb_overhang = 0.8;     // MEASURE: how far the USB-C socket sticks out past the PCB edge
usb_socket_h = 3.2;     // USB-C socket height above the PCB
usb_gap = 0.5;          // space between the socket and the bottom wall
usb_plug_w = 13;        // opening for the plug's moulded grip
usb_plug_h = 7.5;

/* [XIAO clamp bar: across the middle of the XIAO, M3 x 6 into 4 mm inserts] */
clamp_w = 5;            // bar width
clamp_t = 3;            // bar thickness (M3 x 6: 3 mm in the bar, 3 mm in the insert)
clamp_press = 0.2;      // how far the bar presses into the XIAO's height
clamp_contact = 6;      // bar touches only |u| <= this; relieved over the edge pads
clamp_relief = 1.2;     // relief depth over the edge pads
clamp_post_d = 8.2;     // post diameter around the insert
clamp_insert_l = 4;     // short M3 insert length
/* [LDR] */
ldr_d = 5.2;            // LDR head diameter + clearance
ldr_u = -22;            // position beside the radar
ldr_v = 41;

/* [Button in the top (12x12 SMD tactile switch, wired to D1 and GND)] */
button = false;
button_base = 12.2;     // pocket size (switch base + 0.2)
button_depth = 3;       // pocket depth = base height, so the base sits flush
button_floor = 1.2;     // material under the pocket
button_d = 20;          // distance of the pocket centre behind the front face
button_slot_l = 6.2;    // contact slots: outside two opposite sides of the base
button_slot_w = 1.7;    //   (12.2 + 2 x 1.7 = 15.6 across the contacts), open from
                        //   the top surface through into the case

/* [Cable, screws, mounting] */
cable_d = 6;            // 5 V cable hole in the bottom and top, near the corner
// Front plate screws: M3 x 8 cylinder head (DIN 912 / ISO 4762) into M3
// heat-set inserts in the plate tabs. Press the inserts in from the outer
// face of each tab (the side the screw comes from).
screw_clear = 3.45;     // clearance hole in the body
head_d = 5.7;           // counterbore for the head
head_h = 3.2;           // counterbore depth (head 3.0, sits just below flush)
insert_hole = 4.175;    // hole for the heat-set insert
insert_l = 5.7;         // MEASURE: insert length
tab_u = 20;             // bottom tabs at u = +-tab_u, top tab at u = 0
tab_w = 9;
tab_len = 9;            // how far the tabs reach behind the plate
tab_t = insert_l + 1.5; // tab height, along the screw
mount_hole = 4;         // wall-mounting holes in the back walls
mount_head = 8;

$fn = 48;
s2 = 1 / sqrt(2);
D = W * s2;             // length of the back walls (legs of the triangle)

// Plate frame -> world: X = u, Y = height, Z = outward normal (depth = -Z).
module plate_frame() {
  multmatrix([[-s2, 0, s2, D / 2],
              [ s2, 0, s2, D / 2],
              [  0, 1,  0, 0],
              [  0, 0,  0, 1]]) children();
}
// Inverse of plate_frame(), turned so the front face lies on z = 0 and the
// part rises from it: used to lay the parts out for printing.
module print_frame() {
  rotate([0, 180, 0])
    multmatrix([[-s2, s2, 0, 0],
                [  0,  0, 1, 0],
                [ s2, s2, 0, -D * s2],
                [  0,  0, 0, 1]]) children();
}

// 2D shape in (u, depth), extruded along the height from v0 to v1.
module along_height(v0, v1) {
  plate_frame() translate([0, v0, 0]) rotate([-90, 0, 0])
    linear_extrude(v1 - v0) children();
}
// Box in plate coordinates: u0..u1, v0..v1, depth d0..d1.
module pbox(u0, u1, v0, v1, d0, d1) {
  plate_frame() translate([u0, v0, -d1]) cube([u1 - u0, v1 - v0, d1 - d0]);
}

module triangle(o, z0, z1) {
  translate([0, 0, z0]) linear_extrude(z1 - z0)
    polygon([[o, o], [D - o, o], [o, D - o]]);
}

// Positions derived from the parts.
xiao_d0 = plate_t + xiao_standoff;               // depth of the XIAO's back face
xiao_v0 = cap + usb_gap + usb_overhang;         // height of its bottom (USB) PCB edge
xiao_l = xiao_len - usb_overhang;                // PCB length
clamp_v = xiao_v0 + xiao_l / 2;                  // height of the clamp bar centre
clamp_d = xiao_d0 + xiao_t - clamp_press;        // depth of the bar's underside
clamp_post_u = xiao_w / 2 + 0.6 + clamp_post_d / 2;
usb_d = xiao_d0 + xiao_pcb + usb_socket_h / 2;   // depth of the socket centre
tab_d = plate_t + tab_len / 2;                   // depth of the screw axes

/* ------------------------------------------------------------------ */
/* Body                                                               */
/* ------------------------------------------------------------------ */

// Clearance hole plus counterbore for a cylinder head, from outside.
module screw_hole_body() {
  translate([0, 0, -1]) cylinder(d = screw_clear, h = cap + 2);
  translate([0, 0, -1]) cylinder(d = head_d, h = head_h + 1);
}
module screw_from_below(u) {
  plate_frame() translate([u, 0, -tab_d]) rotate([-90, 0, 0]) screw_hole_body();
}
module screw_from_above(u) {
  plate_frame() translate([u, H, -tab_d]) rotate([90, 0, 0]) screw_hole_body();
}

// Countersunk from the inside: the screw is driven through the open front.
module mount_holes_x_wall() {
  for (z = [H * 0.3, H * 0.7])
    translate([-1, D * 0.35, z]) rotate([0, 90, 0]) {
      cylinder(d = mount_hole, h = wall + 2);
      translate([0, 0, wall + 1 - mount_head / 2 + 0.01]) cylinder(d1 = 0, d2 = mount_head, h = mount_head / 2);
    }
}

// Thicker area under the top wall around the button pocket.
module button_boss() {
  b = button_base / 2 + 2;
  bd = button_base / 2 + button_slot_w + 2;
  intersection() {
    pbox(-b, b, min(H - button_depth - button_floor, H - cap), H - cap + 0.01, button_d - bd, button_d + bd);
    triangle(0, 0, H);
  }
}

module button_cut() {
  p = button_base / 2;
  // pocket the switch base nestles in
  pbox(-p, p, H - button_depth, H + 1, button_d - p, button_d + p);
  // contact slots just outside two opposite sides of the base, from the top
  // surface through into the case
  for (s = [-1, 1]) {
    dc = button_d + s * (p + button_slot_w / 2);
    pbox(-button_slot_l / 2, button_slot_l / 2, min(H - button_depth - button_floor, H - cap) - 1, H + 1,
         dc - button_slot_w / 2 - 0.01, dc + button_slot_w / 2);
  }
}

module body() {
  difference() {
    union() {
      difference() {
        triangle(0, 0, H);
        triangle(wall, cap, H - cap);
      }
      if (button) button_boss();
    }
    if (button) button_cut();
    // USB-C plug opening in the bottom (fits the moulded grip of the plug)
    along_height(-1, cap + 1) translate([0, usb_d])
      hull() for (s = [-1, 1]) translate([s * (usb_plug_w - usb_plug_h) / 2, 0]) circle(d = usb_plug_h);
    // 5 V cable, in the bottom next to the corner
    translate([wall + cable_d / 2 + 1, wall + cable_d / 2 + 1, -1]) cylinder(d = cable_d, h = H + 2);
    // screws for the front plate
    for (s = [-1, 1]) screw_from_below(s * tab_u);
    screw_from_above(0);
    // wall mounting
    mount_holes_x_wall();
    mirror([1, -1, 0]) mount_holes_x_wall();
  }
}

/* ------------------------------------------------------------------ */
/* Front plate                                                        */
/* ------------------------------------------------------------------ */

// Screw tab with a heat-set insert hole opening on the screw side
// (from_below: bottom face, else top face) and room for the screw tip.
module tab(u, v0, from_below) {
  difference() {
    pbox(u - tab_w / 2, u + tab_w / 2, v0, v0 + tab_t, plate_t - 0.01, plate_t + tab_len);
    plate_frame() translate([u, from_below ? v0 : v0 + tab_t, -tab_d]) rotate([from_below ? -90 : 90, 0, 0]) {
      translate([0, 0, -1]) cylinder(d = insert_hole, h = insert_l + 0.3 + 1);
      translate([0, 0, -1]) cylinder(d = 3.2, h = tab_t + 2);
    }
  }
}

module front() {
  v_lo = cap + fit;
  v_hi = H - cap - fit;
  difference() {
    union() {
      // the plate: the opening of the body, shrunk by the fit clearance
      intersection() {
        triangle(wall + fit, v_lo, v_hi);
        plate_frame() translate([-W, 0, -plate_t]) cube([2 * W, H, plate_t]);
      }
      // screw tabs
      for (s = [-1, 1]) tab(s * tab_u, v_lo, true);
      tab(0, v_hi - tab_t, false);

      // radar: locating rim around the board
      rw = radar_w + 0.4;
      rh = radar_h + 0.4;
      difference() {
        pbox(-rw / 2 - 1.2, rw / 2 + 1.2, radar_v - rh / 2 - 1.2, radar_v + rh / 2 + 1.2, plate_t - 0.01, plate_t + radar_rim);
        pbox(-rw / 2, rw / 2, radar_v - rh / 2, radar_v + rh / 2, plate_t - 1, plate_t + radar_rim + 1);
      }

      // XIAO: pad to tape its back face to (clear of the edge pads)
      pbox(-xiao_w / 2 + 2.5, xiao_w / 2 - 2.5, xiao_v0 + 4, xiao_v0 + xiao_l - 2, plate_t - 0.01, xiao_d0);
      // ledges under the USB end, outside the plug opening
      for (s = [-1, 1])
        pbox(s > 0 ? usb_plug_w / 2 + 0.3 : -xiao_w / 2 + 0.2,
             s > 0 ? xiao_w / 2 - 0.2 : -usb_plug_w / 2 - 0.3,
             v_lo, xiao_v0, plate_t - 0.01, xiao_d0 + xiao_pcb);
      // stop above the far end (takes the force when the USB plug goes in)
      pbox(-5, 5, xiao_v0 + xiao_l + 0.2, xiao_v0 + xiao_l + 2.7, plate_t - 0.01, xiao_d0 + xiao_pcb + 1);

      // posts for the XIAO clamp bar
      for (s = [-1, 1]) clamp_post(s * clamp_post_u);

      // LDR: sleeve behind its hole
      plate_frame() translate([ldr_u, ldr_v, -plate_t - 4]) cylinder(d = ldr_d + 3, h = 4.01);
    }
    // thin window in front of the radar antennas
    pbox(-(radar_w + 0.4) / 2, (radar_w + 0.4) / 2, radar_v - (radar_h + 0.4) / 2, radar_v + (radar_h + 0.4) / 2,
         radar_window, plate_t + 0.01);
    // LDR hole
    plate_frame() translate([ldr_u, ldr_v, -plate_t - 5]) cylinder(d = ldr_d, h = plate_t + 6);
  }
}

// Post from the plate up to the clamp bar, with a 4 mm insert hole in its top.
module clamp_post(u) {
  difference() {
    plate_frame() translate([u, clamp_v, -clamp_d]) cylinder(d = clamp_post_d, h = clamp_d - plate_t + 0.01);
    plate_frame() translate([u, clamp_v, -clamp_d - 1]) cylinder(d = insert_hole, h = clamp_insert_l + 0.4 + 1);
  }
}

/* ------------------------------------------------------------------ */
/* XIAO clamp bar                                                     */
/* ------------------------------------------------------------------ */

module clamp_bar() {
  half = clamp_post_u + clamp_post_d / 2;
  difference() {
    pbox(-half, half, clamp_v - clamp_w / 2, clamp_v + clamp_w / 2, clamp_d, clamp_d + clamp_t);
    // relief over the edge pads and their wires: the bar only presses the middle
    for (s = [-1, 1])
      pbox(s > 0 ? clamp_contact : -clamp_post_u + clamp_post_d / 2 - 0.01,
           s > 0 ? clamp_post_u - clamp_post_d / 2 + 0.01 : -clamp_contact,
           clamp_v - clamp_w / 2 - 1, clamp_v + clamp_w / 2 + 1, clamp_d - 0.01, clamp_d + clamp_relief);
    for (s = [-1, 1])
      plate_frame() translate([s * clamp_post_u, clamp_v, -clamp_d - clamp_t - 1]) cylinder(d = screw_clear, h = clamp_t + 2);
  }
}

/* ------------------------------------------------------------------ */
/* Board stand-ins (assembly view only)                               */
/* ------------------------------------------------------------------ */

module boards() {
  color("seagreen") pbox(-radar_w / 2, radar_w / 2, radar_v - radar_h / 2, radar_v + radar_h / 2,
                         radar_window, radar_window + 1.0);
  color("royalblue") pbox(-xiao_w / 2, xiao_w / 2, xiao_v0, xiao_v0 + xiao_l, xiao_d0, xiao_d0 + xiao_pcb);
  color("silver") pbox(-4.5, 4.5, xiao_v0 - usb_overhang, xiao_v0 + 7.3, xiao_d0 + xiao_pcb, xiao_d0 + xiao_pcb + usb_socket_h);
  color("dimgray") pbox(-6, 6, xiao_v0 + 8, xiao_v0 + xiao_l - 2, xiao_d0 + xiao_pcb, xiao_d0 + xiao_t);
  color("orange") plate_frame() translate([ldr_u, ldr_v, -plate_t - 4]) cylinder(d = 5, h = 4);
}

// Clamp bar laid flat, top face down.
module clamp_print() {
  translate([0, 0, clamp_d + clamp_t]) rotate([180, 0, 0]) print_frame() clamp_bar();
}

if (part == "assembly") {
  color("lightgray", 0.6) body();
  color("white") front();
  color("tomato") clamp_bar();
  boards();
} else if (part == "body") {
  print_frame() body();
} else if (part == "front") {
  print_frame() front();
} else if (part == "clamp") {
  clamp_print();
} else if (part == "print") {
  print_frame() body();
  translate([0, H + 10, 0]) print_frame() front();
  translate([0, -20, 0]) clamp_print();
}
