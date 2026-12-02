// AirMouse clip-on pod for the Redmi Buds 6 Play charging case.
//
// The earbud case sits in a shallow fitted cup on top of the pod; the
// electronics live in the bay underneath. The case is not modified.
//
// Two printed parts:
//   part = "base" : electronics tub (print floor-down, no supports)
//   part = "top"  : plate + case cup (print plate-down, no supports)
//   part = "both" : preview assembled, with dummy parts
//   part = "layout": base with the parts in place (check for collisions)
//
// Render STLs:
//   openscad -D 'part="base"' -o pod_base.stl airmouse_pod.scad
//   openscad -D 'part="top"'  -o pod_top.stl  airmouse_pod.scad
//
// Coordinates: pod centered at XY origin. FRONT (-Y) = USB port side,
// facing you while you hold it. +Z = up (towards the case lid).

part = "both";

/* ================= MEASURE THESE ON YOUR CASE ================= */
// Official spec: 53.9 x 53.9 x 27.4 mm. Footprint curvature is a guess.
case_l      = 53.9;  // X (left-right)
case_w      = 53.9;  // Y (front-back)
case_h      = 27.4;
case_r_xy   = 14;    // corner radius seen from above (case_l/2 = round)
case_r_bot  = 6;     // radius of the bottom edge rounding
fit         = 0.3;   // gap between case and cup (raise if too tight)

// If the case's own USB-C port sits low enough that the cup wall would
// cover it, enable a notch on that side.
case_port_notch  = false;
case_port_side   = "back"; // "front" | "back" | "left" | "right"
case_port_width  = 13;

/* ================= Pod ================= */
cup_h    = 6;    // how far the cup walls rise up the case
wall     = 3;    // base side wall (half of it is the plate rabbet)
rabbet   = 1.5;  // plate sits in a step cut into the top of the base wall
floor_t  = 1.5;
bay_h    = 8;    // free height: TP4056 (~3.5) + battery (4) stacked
plate_t  = 2.0;

/* ================= Parts (mm) ================= */
mcu        = [18, 22.5];  // ESP32-C3 Super Mini (W, L), USB-C on the front edge
mcu_lift   = 1.2;         // rails under the board (room for wires on its pins)
imu        = [16, 21];    // GY-521, long side along Y
tp         = [28, 17];    // TP4056 module (X, Y), its own USB port removed
tp_h       = 3.5;         // TP4056 height without USB port
bat        = [30, 20];    // 402030 LiPo (X, Y), 4 mm thick, stacked on the TP4056
sw_body    = [4.4, 8.6];  // SS12D00 slide switch body (X, Y)

screw_d    = 1.7;   // pilot for M2 self-tapping screw
screw_head = 4.0;   // M2 countersunk head diameter
boss_d     = 6;

$fn = 48;

/* ================= Derived ================= */
in_l = case_l + 2 * fit;            // inner bay size = case + fit
in_w = case_w + 2 * fit;
in_r = case_r_xy + fit;
out_l = in_l + 2 * wall;
out_w = in_w + 2 * wall;
out_r = in_r + wall;
base_h = floor_t + bay_h + plate_t;
plate_l = in_l + 2 * rabbet;
plate_w = in_w + 2 * rabbet;
plate_r = in_r + rabbet;
hx = in_l / 2;                       // inner half sizes
hy = in_w / 2;

// screw bosses: front-left, front-right, right-middle (free of parts). They
// must sit under the case's FLAT bottom, otherwise the cup's fillet covers the heads.
flat_c   = [case_l / 2 - case_r_xy, case_w / 2 - case_r_xy];
boss_off = max(case_r_xy - case_r_bot - screw_head / 2 - 0.5, 0) * 0.7071;
bosses = [[-(flat_c[0] + boss_off), -(flat_c[1] + boss_off)],
          [ (flat_c[0] + boss_off), -(flat_c[1] + boss_off)],
          [case_l / 2 - case_r_bot - screw_head / 2 - 0.5, 4]];
echo(str("screw positions: ", bosses));

// part placement (rect = [x0, y0, x1, y1])
// The Super Mini's antenna is at its back end (y = -4.75): keep the battery
// and charger >10 mm behind it.
mcu_rect  = [-mcu[0] / 2, -hy, mcu[0] / 2, -hy + mcu[1]];
imu_rect  = [-hx, -12, -hx + imu[0], -12 + imu[1]];
tp_rect   = [-tp[0] / 2, hy - tp[1], tp[0] / 2, hy];
bat_rect  = [-bat[0] / 2, hy - 0.25 - bat[1], bat[0] / 2, hy - 0.25];
sw_y      = -3;
sw_rect   = [hx - sw_body[0], sw_y - sw_body[1] / 2, hx, sw_y + sw_body[1] / 2];

usb_z = floor_t + mcu_lift + 1.0 + 1.6;  // Super Mini USB-C centerline

/* ================= Helpers ================= */
module rrect(l, w, r) {
    r2 = min(r, min(l, w) / 2 - 0.01);
    offset(r = r2) square([l - 2 * r2, w - 2 * r2], center = true);
}

module rrect_slot(w, h, r) {  // rounded rectangle in the XZ plane
    rotate([90, 0, 0]) linear_extrude(height = 20, center = true) rrect(w, h, r);
}

// The earbud case (rounded box with rounded bottom edge), grown by f.
module case_solid(f = 0) {
    n = 8;
    hull() {
        for (i = [0 : n]) {
            a = 90 * i / n;
            inset = case_r_bot * (1 - sin(a));
            translate([0, 0, case_r_bot * (1 - cos(a))])
                linear_extrude(0.01)
                    rrect(case_l + 2 * f - 2 * inset, case_w + 2 * f - 2 * inset,
                          max(case_r_xy + f - inset, 0.5));
        }
        translate([0, 0, case_h - 0.01])
            linear_extrude(0.01) rrect(case_l + 2 * f, case_w + 2 * f, case_r_xy + f);
    }
}

module fence(r, h = 1.2, t = 0.8) {  // low locating rim around a part
    linear_extrude(h) difference() {
        translate([r[0] - t, r[1] - t]) square([r[2] - r[0] + 2 * t, r[3] - r[1] + 2 * t]);
        translate([r[0], r[1]]) square([r[2] - r[0], r[3] - r[1]]);
    }
}

/* ================= Base ================= */
module base() {
    difference() {
        union() {
            difference() {
                linear_extrude(base_h) rrect(out_l, out_w, out_r);
                // bay
                translate([0, 0, floor_t]) linear_extrude(base_h) rrect(in_l, in_w, in_r);
                // plate rabbet
                translate([0, 0, base_h - plate_t])
                    linear_extrude(plate_t + 1) rrect(plate_l, plate_w, plate_r);
            }
            // features inside the bay (clipped to the bay outline)
            intersection() {
                translate([0, 0, floor_t]) union() {
                    // Super Mini: two rails + fence
                    for (sx = [-1, 1])
                        translate([sx * (mcu[0] / 2 - 1.5) - 0.75, -hy, 0])
                            cube([1.5, mcu[1], mcu_lift]);
                    fence(mcu_rect, mcu_lift + 1.2);
                    fence(imu_rect);
                    fence(tp_rect);   // battery is taped on top of the TP4056
                    fence(sw_rect);
                    // screw bosses up to the plate
                    for (b = bosses) translate([b[0], b[1], 0])
                        cylinder(d = boss_d, h = bay_h);
                }
                linear_extrude(base_h) rrect(in_l, in_w, in_r);
            }
        }
        // screw pilot holes
        for (b = bosses) translate([b[0], b[1], floor_t + 0.6])
            cylinder(d = screw_d, h = base_h);
        // Super Mini USB-C: through hole + outside counterbore for the cable overmold
        translate([0, -hy - wall / 2, usb_z]) rrect_slot(9.6, 4.0, 1.6);
        translate([0, -hy - wall - 10 + 0.6, usb_z])
            rotate([90, 0, 0]) linear_extrude(height = 20, center = true) rrect(13, 7.5, 2.5);
        // slide switch lever slot (right wall)
        translate([hx + wall / 2, sw_y, floor_t + 1.75])
            rotate([0, 0, 90]) rrect_slot(5, 2.6, 0.8);
    }
}

/* ================= Top (plate + case cup) ================= */
module top() {
    difference() {
        union() {
            linear_extrude(plate_t) rrect(plate_l - 0.3, plate_w - 0.3, plate_r - 0.15);
            // cup walls
            translate([0, 0, plate_t]) difference() {
                linear_extrude(cup_h) rrect(plate_l - 0.3, plate_w - 0.3, plate_r - 0.15);
                translate([0, 0, -fit]) case_solid(fit);
            }
        }
        // countersunk screw holes (heads flush with the cup floor)
        for (b = bosses) translate([b[0], b[1], 0]) {
            translate([0, 0, -1]) cylinder(d = 2.3, h = plate_t + 2);
            translate([0, 0, plate_t - 1.2]) cylinder(d1 = 2.3, d2 = screw_head, h = 1.21);
        }
        // optional notch for the case's own charging port
        if (case_port_notch) {
            dir = case_port_side == "front" ? [0, -1] :
                  case_port_side == "back"  ? [0,  1] :
                  case_port_side == "left"  ? [-1, 0] : [1, 0];
            translate([dir[0] * (plate_l / 2), dir[1] * (plate_w / 2), plate_t + cup_h / 2 + 0.5])
                cube([dir[0] == 0 ? case_port_width : 10,
                      dir[1] == 0 ? case_port_width : 10, cup_h + 1], center = true);
        }
    }
}

/* ================= Preview dummies ================= */
module dummies() {
    z0 = floor_t;
    color("royalblue") translate([mcu_rect[0], mcu_rect[1], z0 + mcu_lift]) cube([mcu[0], mcu[1], 1]);
    color("silver") translate([-4.5, -hy - 0.5, z0 + mcu_lift + 1]) cube([9, 7.5, 3.2]);
    color("purple") translate([imu_rect[0], imu_rect[1], z0]) cube([imu[0], imu[1], 2.6]);
    color("green") translate([tp_rect[0], tp_rect[1], z0]) cube([tp[0], tp[1], tp_h]);
    color("orange") translate([bat_rect[0], bat_rect[1], z0 + tp_h + 0.3]) cube([bat[0], bat[1], 4]);
    color("dimgray") translate([sw_rect[0], sw_rect[1], z0]) cube([sw_body[0], sw_body[1], 3.5]);
}

if (part == "base") base();
else if (part == "top") top();
else if (part == "layout") { base(); dummies(); }  // top view of part placement
else {
    base();
    %dummies();
    translate([0, 0, base_h - plate_t]) top();
    %translate([0, 0, base_h + 0.01]) case_solid();
}
