// ============================================================================
// VibePod One Mini (V1.0 Standard MX Cross-Stem + Lanyard Edition)
// Parametric OpenSCAD Source — Units: mm
// Body Size: 70.0 (H) x 46.0 (W) x 17.5 (D) | PCB: 64.0 x 42.0 x 1.6 mm
// ============================================================================

$fn = 48;

// Select part to render: "front", "rear", "knob", "lightpipe", "assembled"
PART = "assembled";

// --- Core Parametric Dimensions (Editable for Printer Tolerance Tuning) ---
OUT_W = 46.0;
OUT_H = 70.0;
R_OUT = 5.6;
WALL  = 1.8;

IN_W = OUT_W - 2 * WALL;     // 42.4 mm (fits 42.0mm PCB + 0.2mm clearance/side)
IN_H = OUT_H - 2 * WALL;     // 66.4 mm
R_IN = R_OUT - WALL;

Z_REAR_OUT  = -8.2;
REAR_WALL_T = 1.6;
Z_REAR_IN   = Z_REAR_OUT + REAR_WALL_T; // -6.6
Z_PCB_BOT   = -0.8;
Z_SPLIT     =  0.8;          // Top of 1.6mm PCB
Z_FRONT_OUT =  9.3;          // Total body thickness = 17.5mm
FRONT_TOP_T = 1.6;
Z_FRONT_IN  = Z_FRONT_OUT - FRONT_TOP_T;

// Standard Cherry MX Positioning Plate (1.5mm thick, 3.5mm above PCB top)
Z_PLATE_BOT = Z_SPLIT + 3.5; // +4.3
PLATE_T     = 1.5;
Z_PLATE_TOP = Z_PLATE_BOT + PLATE_T; // +5.8
MX_PITCH    = 19.05;
MX_HOLE     = 14.15;         // 14.0mm + 0.15mm print clearance

K1_POS = [0.0, -22.50];
K2_POS = [-MX_PITCH/2, -22.50 + MX_PITCH];
K3_POS = [ MX_PITCH/2, -22.50 + MX_PITCH];

WELL_W  = 39.6;
WELL_H  = 39.6;
WELL_CY = -12.975;

SCREWS = [[-18.0, 29.2], [18.0, 29.2], [-18.0, -29.2], [18.0, -29.2]];
M2_CLEAR_D  = 2.3;
M2_CBORE_D  = 4.4;
M2_INSERT_D = 3.2;           // For M2 x 3.5mm OD brass heat-set insert

LANYARD_POS = [-21.8, 34.8];
LANYARD_OD  = 9.6;
LANYARD_ID  = 4.4;

EC11_X   = 13.0;
PWR_SW_X = -3.5;
LED_Y    = 12.5;
LED_XS   = [-14.2, -8.6, -3.0, 2.6, 8.2];
MODE_X   = 14.8;
MIC_POS  = [14.2, 22.5];

// --- Helpers ---
module rounded_rect_2d(w, h, r) {
    offset(r = r) square([w - 2*r, h - 2*r], center = true);
}

module rounded_slab(w, h, z0, z1, r) {
    translate([0, 0, z0])
        linear_extrude(height = z1 - z0)
            rounded_rect_2d(w, h, r);
}

module stadium_y(w, h, y0, y1, cx, cz) {
    translate([cx, y0, cz])
        rotate([-90, 0, 0])
            linear_extrude(height = y1 - y0)
                rounded_rect_2d(w, h, min(1.4, h/2 - 0.1));
}

// --- Part 1: Front Shell ---
module front_shell() {
    difference() {
        union() {
            difference() {
                union() {
                    rounded_slab(OUT_W, OUT_H, Z_SPLIT, Z_FRONT_OUT, R_OUT);
                    // Top-Left Lanyard Lug
                    hull() {
                        translate([LANYARD_POS[0], LANYARD_POS[1], Z_SPLIT]) cylinder(d=LANYARD_OD, h=4.4);
                        translate([-17.0, 29.8, Z_SPLIT]) cylinder(d=LANYARD_OD*0.9, h=4.4);
                    }
                }
                rounded_slab(IN_W, IN_H, Z_SPLIT - 0.5, Z_FRONT_IN, R_IN);
                rounded_slab(IN_W + 1.9, IN_H + 1.9, Z_SPLIT - 0.1, Z_SPLIT + 1.25, R_IN + 0.95);
            }
            // 1.5mm Integrated MX Plate
            intersection() {
                translate([0, WELL_CY, 0]) rounded_slab(IN_W + 1.2, WELL_H + 3.0, Z_PLATE_BOT, Z_PLATE_TOP, 2.0);
                rounded_slab(OUT_W, OUT_H, Z_SPLIT, Z_FRONT_OUT, R_OUT);
            }
            // 4x M2 Insert Bosses
            for (s = SCREWS) {
                z_top = (s[1] > 10) ? Z_FRONT_IN + 0.5 : Z_PLATE_BOT + 0.5;
                translate([s[0], s[1], Z_SPLIT + 0.2]) cylinder(d=5.6, h=z_top - (Z_SPLIT + 0.2));
            }
            // Mic Acoustic Boss
            translate([MIC_POS[0], MIC_POS[1], Z_FRONT_IN - 2.2]) cylinder(d=5.2, h=2.5);
        }

        // Recessed Keypad Well
        translate([0, WELL_CY, 0]) rounded_slab(WELL_W, WELL_H, Z_PLATE_TOP, Z_FRONT_OUT + 1.0, 2.4);

        // 3x MX Square Cutouts (14.15 x 14.15 mm)
        for (k = [K1_POS, K2_POS, K3_POS])
            translate([k[0], k[1], (Z_PLATE_BOT + Z_PLATE_TOP)/2])
                cube([MX_HOLE, MX_HOLE, PLATE_T + 2.0], center = true);

        // 2U PCB Stabilizer Cutouts around K1
        for (sx = [-11.9, 11.9])
            translate([sx, K1_POS[1], (Z_PLATE_BOT + Z_PLATE_TOP)/2])
                cube([7.0, 14.4, PLATE_T + 2.0], center = true);
        translate([0, K1_POS[1] + 5.8, (Z_PLATE_BOT + Z_PLATE_TOP)/2])
            cube([24.0, 4.0, PLATE_T + 2.0], center = true);

        // 4x M2 Heat-Set Insert Bores
        for (s = SCREWS)
            translate([s[0], s[1], Z_SPLIT]) cylinder(d=M2_INSERT_D, h=4.2);

        // Lanyard Hole
        translate([LANYARD_POS[0], LANYARD_POS[1], Z_SPLIT - 1.0]) cylinder(d=LANYARD_ID, h=10.0);

        // 1511 Speaker Micro-Grille
        for (row = [0:4], col = [0:8]) {
            gx = -16.0 + col*2.4 + ((row % 2) * 1.2);
            gy = 17.5 + row*2.3;
            if (gx < 5.5) translate([gx, gy, Z_FRONT_IN - 0.5]) cylinder(d=1.25, h=3.0, $fn=16);
        }

        // Mic Port
        translate([MIC_POS[0], MIC_POS[1], Z_FRONT_IN - 3.0]) cylinder(d=1.8, h=5.5);

        // 5+1 Light-Pipe Slots
        for (x = LED_XS) translate([x, LED_Y, 0]) rounded_slab(4.45, 2.05, Z_FRONT_IN - 0.5, Z_FRONT_OUT + 0.5, 0.65);
        translate([MODE_X, LED_Y, Z_FRONT_IN - 0.5]) cylinder(d=2.2, h=3.0);

        // Side Port Clearances
        translate([EC11_X, OUT_H/2 - 4.0, 0]) rotate([-90, 0, 0]) cylinder(d=7.4, h=6.0);
        stadium_y(7.4, 3.4, OUT_H/2 - 4.0, OUT_H/2 + 2.0, PWR_SW_X, 0);
        stadium_y(9.6, 3.8, -OUT_H/2 - 2.0, -OUT_H/2 + 4.0, 0, 0);
    }
}

// --- Part 2: Rear Shell ---
module rear_shell() {
    difference() {
        union() {
            difference() {
                rounded_slab(OUT_W, OUT_H, Z_REAR_OUT, Z_SPLIT, R_OUT);
                rounded_slab(IN_W, IN_H, Z_REAR_IN, Z_SPLIT + 0.5, R_IN);
            }
            // Stepped Mating Lip
            difference() {
                rounded_slab(IN_W + 1.65, IN_H + 1.65, Z_SPLIT - 0.2, Z_SPLIT + 1.10, R_IN + 0.82);
                rounded_slab(IN_W + 0.05, IN_H + 0.05, Z_SPLIT - 0.5, Z_SPLIT + 1.50, R_IN + 0.02);
            }
            // Top-Left Lanyard Lug Lower Half
            hull() {
                translate([LANYARD_POS[0], LANYARD_POS[1], Z_SPLIT - 4.4]) cylinder(d=LANYARD_OD, h=4.4);
                translate([-17.0, 29.8, Z_SPLIT - 4.4]) cylinder(d=LANYARD_OD*0.9, h=4.4);
            }
            // 4x PCB Support Standoffs
            for (s = SCREWS)
                translate([s[0], s[1], Z_REAR_IN - 0.2]) cylinder(d=5.6, h=Z_PCB_BOT - Z_REAR_IN + 0.2);
            // Battery Cradle Ribs
            translate([-15.0, -16.0, Z_REAR_IN + 0.9]) cube([1.2, 22.0, 2.0], center=true);
            translate([ 12.0, -16.0, Z_REAR_IN + 0.9]) cube([1.2, 22.0, 2.0], center=true);
            translate([ -1.5,  -0.2, Z_REAR_IN + 0.9]) cube([18.0, 1.2, 2.0], center=true);
        }
        for (s = SCREWS) {
            translate([s[0], s[1], Z_REAR_OUT - 1.0]) cylinder(d=M2_CLEAR_D, h=10.0);
            translate([s[0], s[1], Z_REAR_OUT - 0.5]) cylinder(d=M2_CBORE_D, h=2.5);
        }
        translate([LANYARD_POS[0], LANYARD_POS[1], Z_REAR_OUT - 1.0]) cylinder(d=LANYARD_ID, h=12.0);
        stadium_y(9.6, 3.8, -OUT_H/2 - 2.0, -OUT_H/2 + 4.0, 0, 0);
        stadium_y(7.4, 3.4, OUT_H/2 - 4.0, OUT_H/2 + 2.0, PWR_SW_X, 0);
        translate([EC11_X, OUT_H/2 - 4.0, 0]) rotate([-90, 0, 0]) cylinder(d=7.4, h=6.0);
        translate([14.5, -24.0, Z_REAR_OUT - 0.5]) cylinder(d=1.6, h=3.0);
    }
}

// --- Part 3: Knurled EC11 Knob ---
module ec11_knob() {
    h = 7.2;
    difference() {
        union() {
            cylinder(d1=10.5, d2=10.96, h=0.8);
            translate([0, 0, 0.6]) cylinder(d=10.96, h=h-1.3);
            translate([0, 0, h-0.9]) cylinder(d1=10.96, d2=9.5, h=0.9);
            translate([0, 0, 0.75]) linear_extrude(height=h-1.6)
                polygon([for (i=[0:127]) let(a=i*360/128, r=5.75+0.22*sin(a*32)) [r*cos(a), r*sin(a)]]);
        }
        intersection() {
            translate([0, 0, -0.3]) cylinder(d=6.18, h=5.7);
            translate([-5.0 + 1.58, 0, 2.7]) cube([10, 10, 6.5], center=true);
        }
    }
}

// --- Part 4: 5+1 Diffused Light-Pipe Bar ---
module light_pipe_bar() {
    union() {
        translate([0.2, LED_Y, 0]) rounded_slab(34.0, 3.2, Z_FRONT_IN - 1.0, Z_FRONT_IN - 0.05, 1.0);
        for (x = LED_XS) translate([x, LED_Y, 0]) rounded_slab(4.15, 1.75, Z_FRONT_IN - 0.3, Z_FRONT_OUT - 0.05, 0.55);
        translate([MODE_X, LED_Y, Z_FRONT_IN - 0.3]) cylinder(d=1.95, h=Z_FRONT_OUT - Z_FRONT_IN + 0.25);
    }
}

if (PART == "front")          rotate([180, 0, 0]) front_shell();
else if (PART == "rear")      rear_shell();
else if (PART == "knob")      ec11_knob();
else if (PART == "lightpipe") light_pipe_bar();
else {
    color([0.85, 0.92, 1.0, 0.45]) front_shell();
    color([0.25, 0.28, 0.34, 0.95]) rear_shell();
    color([0.98, 0.98, 1.0, 0.85]) light_pipe_bar();
    color([0.85, 0.87, 0.90, 1.0]) translate([EC11_X, OUT_H/2 + 0.6, 0]) rotate([-90, 0, 0]) ec11_knob();
}
