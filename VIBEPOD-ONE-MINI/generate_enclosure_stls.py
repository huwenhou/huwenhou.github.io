"""
VibePod One Mini (V1.0 Standard MX Cross-Stem + Lanyard Edition)
Parametric Exact-Manifold 3D Printable Enclosure Generator (manifold3d + trimesh)

Outer Body Dimensions: 70.0 mm (H) x 46.0 mm (W) x 17.5 mm (D)
PCB Envelope:          64.0 mm (H) x 42.0 mm (W) x  1.6 mm (T) (4-Layer ENIG)
Key Switches:          3x Standard Cherry MX (+) Hot-Swap (19.05mm pitch, 1U+1U+2U)
Lanyard Hole:          Integrated Top-Left Reinforced Eyelet (Ø4.4mm through-hole)
Rotary Knob:           Ø11.5mm Knurled Knob for Standard 6mm D-Shaft EC11 Encoder

Outputs (100% Watertight Binary STLs):
  - stl/01_front_shell.stl
  - stl/02_rear_shell.stl
  - stl/03_knurled_knob_ec11.stl
  - stl/04_light_pipe_bar.stl
  - stl/00_assembled_reference.stl
"""

import os
import math
import numpy as np
import manifold3d as m3d
import trimesh

# =============================================================================
# 1. Parametric Mechanical Dimensions (All units in mm)
# =============================================================================
OUT_W = 46.0
OUT_H = 70.0
R_OUT = 5.6
WALL = 1.8

IN_W = OUT_W - 2 * WALL       # 42.4 mm (fits 42.0 mm PCB with 0.2mm clearance/side)
IN_H = OUT_H - 2 * WALL       # 66.4 mm (fits 64.0 mm PCB with 1.2mm Y room)
R_IN = R_OUT - WALL           # 3.8 mm

# Z-Axis Stackup (Z = 0.0 is PCB mid-plane; PCB spans Z = -0.8 to +0.8 mm)
PCB_T = 1.6
Z_PCB_BOT = -PCB_T / 2.0      # -0.8
Z_PCB_TOP = +PCB_T / 2.0      # +0.8

Z_REAR_OUT = -8.2             # Rear outer surface
REAR_WALL_T = 1.6
Z_REAR_IN = Z_REAR_OUT + REAR_WALL_T  # -6.6 (5.8mm cavity below PCB for 4.5mm LiPo + components)

Z_SPLIT = Z_PCB_TOP           # +0.8 (Clean mating split line right at PCB top!)
Z_FRONT_OUT = +9.3            # Front outer surface (Total body height = 17.5 mm!)
FRONT_TOP_T = 1.6
Z_FRONT_IN = Z_FRONT_OUT - FRONT_TOP_T # +7.7

# Standard Cherry MX Positioning Plate inside Lower Keypad Well
# MX Spec: 3.5mm below plate to PCB top -> plate spans Z = +4.3 to +5.8 mm (1.5mm thick)
Z_PLATE_BOT = Z_PCB_TOP + 3.5 # +4.3
PLATE_T = 1.5
Z_PLATE_TOP = Z_PLATE_BOT + PLATE_T # +5.8

# Standard 19.05 mm MX Switch Coordinates (2+1 Compact Layout)
MX_PITCH = 19.05
MX_HOLE = 14.15               # 14.0mm nominal + 0.15mm 3D-print clearance
K1_POS = (0.0, -22.50)        # 2U PTT Main Key
K2_POS = (-MX_PITCH / 2.0, -22.50 + MX_PITCH)  # (-9.525, -3.45) 1U Send/Lang
K3_POS = (+MX_PITCH / 2.0, -22.50 + MX_PITCH)  # (+9.525, -3.45) 1U Play/BT

# Keypad Recessed Well (2U x 2U = 38.1 x 38.1 mm + clearance)
WELL_W = 39.6
WELL_H = 39.6
WELL_CY = -12.975             # Centered between K1 (-22.5) and K2/K3 (-3.45)

# 4x Corner M2 Screw / Heat-Set Insert Coordinates
SCREW_COORDS = [(-18.0, 29.2), (18.0, 29.2), (-18.0, -29.2), (18.0, -29.2)]
M2_CLEAR_D = 2.3              # Rear screw through-hole
M2_CBORE_D = 4.4              # Rear countersunk/socket head pocket
M2_CBORE_DEPTH = 2.0
M2_INSERT_D = 3.2             # Front bore for M2x3.5mm brass heat-set insert
M2_INSERT_DEPTH = 4.2

# Top-Left Reinforced Lanyard Hole
LANYARD_POS = (-21.8, 34.8)
LANYARD_OD = 9.6              # R = 4.8 mm
LANYARD_ID = 4.4              # Ø4.4 mm through-hole (fits paracord/ring)

# Top-Right EC11 Rotary Encoder Shaft & Power Switch & Bottom USB-C
EC11_X = 13.0
PWR_SW_X = -3.5
USBC_W = 9.6
USBC_H = 3.8

# Front Upper Acoustic & 5-LED Bar Positions
LED_Y = 12.5
LED_XS = [-14.2 + i * 5.6 for i in range(5)]
MODE_LED_X = 14.8
MIC_POS = (14.2, 22.5)


# =============================================================================
# 2. Geometry Primitives via manifold3d
# =============================================================================
def rounded_rect_2d(w, h, r, segs=12):
    """Returns CCW 2D polygon points for a centered rounded rectangle."""
    r = min(r, w / 2.0 - 1e-4, h / 2.0 - 1e-4)
    rx, ry = w / 2.0 - r, h / 2.0 - r
    corners = [
        ( rx,  ry, 0.0, math.pi * 0.5),
        (-rx,  ry, math.pi * 0.5, math.pi),
        (-rx, -ry, math.pi, math.pi * 1.5),
        ( rx, -ry, math.pi * 1.5, math.pi * 2.0),
    ]
    pts = []
    for cx, cy, a0, a1 in corners:
        for i in range(segs):
            a = a0 + (a1 - a0) * (i / segs)
            pts.append([cx + math.cos(a) * r, cy + math.sin(a) * r])
    return np.array(pts, dtype=np.float64)


def extrude_rounded_box(w, h, z0, z1, r, segs=12):
    cs = m3d.CrossSection([rounded_rect_2d(w, h, r, segs)])
    return m3d.Manifold.extrude(cs, z1 - z0).translate([0, 0, z0])


def chamfered_rounded_slab(w, h, z0, z1, r, chamf_bot=0.0, chamf_top=0.0, segs=12):
    """Creates a rounded slab with clean 45-degree edge chamfers via convex hull of slices."""
    parts = []
    if chamf_bot > 0:
        parts.append(extrude_rounded_box(w - 2 * chamf_bot, h - 2 * chamf_bot, z0, z0 + 0.02, max(0.5, r - chamf_bot), segs))
        parts.append(extrude_rounded_box(w, h, z0 + chamf_bot, z0 + chamf_bot + 0.02, r, segs))
    else:
        parts.append(extrude_rounded_box(w, h, z0, z0 + 0.02, r, segs))

    if chamf_top > 0:
        parts.append(extrude_rounded_box(w, h, z1 - chamf_top - 0.02, z1 - chamf_top, r, segs))
        parts.append(extrude_rounded_box(w - 2 * chamf_top, h - 2 * chamf_top, z1 - 0.02, z1, max(0.5, r - chamf_top), segs))
    else:
        parts.append(extrude_rounded_box(w, h, z1 - 0.02, z1, r, segs))

    return m3d.Manifold.compose(parts).hull()


def cyl_z(d, z0, z1, x=0.0, y=0.0, segs=48):
    return m3d.Manifold.cylinder(z1 - z0, d / 2.0, d / 2.0, segs).translate([x, y, z0])


def box(w, h, d, cx=0.0, cy=0.0, cz=0.0):
    return m3d.Manifold.cube([w, h, d], center=True).translate([cx, cy, cz])


def stadium_slot_y(w, h, y0, y1, cx=0.0, cz=0.0, r=1.4, segs=12):
    """Creates a rounded slot cut along the Y axis (for USB-C / power switch)."""
    cs = m3d.CrossSection([rounded_rect_2d(w, h, min(r, h / 2.0 - 0.05), segs)])
    m = m3d.Manifold.extrude(cs, y1 - y0)
    # Rotate from Z-extrusion to Y-extrusion
    return m.rotate([-90, 0, 0]).translate([cx, y0, cz])


def manifold_to_trimesh(mf):
    mesh = mf.to_mesh()
    verts = np.array(mesh.vert_properties[:, :3], dtype=np.float64)
    faces = np.array(mesh.tri_verts, dtype=np.int64)
    tm = trimesh.Trimesh(vertices=verts, faces=faces, process=True)
    tm.fix_normals()
    return tm


# =============================================================================
# 3. Part 1: Front Shell (01_front_shell.stl)
#    Includes: 1.5mm MX Switch Plate, 3x MX Cutouts + 2U Stabilizer Cutouts,
#    Speaker Grille, Mic Acoustic Port, 5+1 Light-Pipe Slots, 4x M2 Insert Bosses,
#    Stepped Mating Lip, and Top-Left Lanyard Lug
# =============================================================================
def build_front_shell():
    # Outer body from split line (+0.8) to front outer face (+9.3) with 0.8mm front chamfer
    outer = chamfered_rounded_slab(OUT_W, OUT_H, Z_SPLIT, Z_FRONT_OUT, R_OUT, chamf_bot=0.0, chamf_top=0.8)

    # Top-left integrated reinforced lanyard lug (Z = +0.8 to +5.2, smoothly blended into corner)
    lx, ly = LANYARD_POS
    lanyard_ring = cyl_z(LANYARD_OD, Z_SPLIT, Z_SPLIT + 4.4, lx, ly, segs=48)
    lanyard_bridge = m3d.Manifold.compose([
        cyl_z(LANYARD_OD, Z_SPLIT, Z_SPLIT + 4.4, lx, ly, segs=36),
        cyl_z(LANYARD_OD * 0.9, Z_SPLIT, Z_SPLIT + 4.4, -17.0, 29.8, segs=36),
    ]).hull()
    outer = outer + lanyard_ring + lanyard_bridge

    # Hollow interior cavity below upper deck (Z = +0.8 to +7.7)
    cavity = extrude_rounded_box(IN_W, IN_H, Z_SPLIT - 0.5, Z_FRONT_IN, R_IN)

    # Stepped mating rabbet groove along inner split edge (matches rear shell lip: 0.95mm wide x 1.25mm tall)
    rabbet_cut = extrude_rounded_box(IN_W + 2.0, IN_H + 2.0, Z_SPLIT - 0.2, Z_SPLIT + 1.25, R_IN + 1.0)
    # Wait: keep outer 0.85mm rim solid, remove inner lip pocket of width 0.95mm -> outer wall is 1.8mm,
    # so inner rabbet spans from IN_W to IN_W + 1.9mm (leaving 0.85mm outer skirt!)
    rabbet_pocket = extrude_rounded_box(IN_W + 1.9, IN_H + 1.9, Z_SPLIT - 0.1, Z_SPLIT + 1.25, R_IN + 0.95)

    shell = outer - cavity - rabbet_pocket

    # Add integrated 1.5mm MX Switch Positioning Plate across the lower keypad well (Z = +4.3 to +5.8)
    plate_slab = extrude_rounded_box(IN_W + 1.2, WELL_H + 3.0, Z_PLATE_BOT, Z_PLATE_TOP, 2.0).translate([0, WELL_CY, 0])
    # Intersect plate with outer envelope so it never pokes outside rounded corners
    shell = shell + (plate_slab ^ outer)

    # Carve Recessed Keypad Well from front outer face down to top of MX plate (Z = +5.8 to +10.0)
    well_cut = extrude_rounded_box(WELL_W, WELL_H, Z_PLATE_TOP, Z_FRONT_OUT + 1.0, 2.4).translate([0, WELL_CY, 0])
    shell = shell - well_cut

    # Add 4x M2 Brass Heat-Set Insert Bosses hanging from inside front shell down to Z = +1.0mm
    bosses = []
    for sx, sy in SCREW_COORDS:
        # Boss top joins upper front wall (+7.7) or underside of MX plate (+4.3)
        z_top = Z_FRONT_IN + 0.5 if sy > 10 else Z_PLATE_BOT + 0.5
        bosses.append(cyl_z(5.6, Z_PCB_TOP + 0.2, z_top, sx, sy, segs=32))
    shell = shell + m3d.Manifold.compose(bosses)

    # Add Internal Mic Acoustic Seal Ring Boss around INMP441 port (creates chamber for 1.5mm silicone ring)
    mx, my = MIC_POS
    mic_boss = cyl_z(5.2, Z_FRONT_IN - 2.2, Z_FRONT_IN + 0.3, mx, my, segs=32)
    shell = shell + mic_boss

    # --- SUBTRACT ALL PRECISION CUTOUTS ---
    cuts = []

    # 1. 3x Standard Cherry MX Square Switch Cutouts (14.15 x 14.15 mm) through the 1.5mm plate
    for kx, ky in [K1_POS, K2_POS, K3_POS]:
        cuts.append(box(MX_HOLE, MX_HOLE, PLATE_T + 2.0, kx, ky, (Z_PLATE_BOT + Z_PLATE_TOP) / 2.0))

    # 2. Standard 2U PCB-Mount Stabilizer Cutouts flanking K1 (X = ±11.90 mm, Y = -22.50 mm)
    for sign in (-1.0, 1.0):
        cuts.append(box(7.0, 14.4, PLATE_T + 2.0, sign * 11.90, K1_POS[1], (Z_PLATE_BOT + Z_PLATE_TOP) / 2.0))
    # Clearance bridge slot for stabilizer steel wire
    cuts.append(box(24.0, 4.0, PLATE_T + 2.0, 0.0, K1_POS[1] + 5.8, (Z_PLATE_BOT + Z_PLATE_TOP) / 2.0))

    # 3. 4x M2 Heat-Set Insert Blind Bores (Ø3.2mm x 4.2mm deep, starting from Z = +1.0mm upward)
    for sx, sy in SCREW_COORDS:
        cuts.append(cyl_z(M2_INSERT_D, Z_PCB_TOP, Z_PCB_TOP + M2_INSERT_DEPTH, sx, sy, segs=28))

    # 4. Top-Left Lanyard Through-Hole (Ø4.4 mm)
    cuts.append(cyl_z(LANYARD_ID, Z_SPLIT - 1.0, Z_FRONT_OUT + 1.0, lx, ly, segs=40))

    # 5. Front Upper 1511 Speaker Micro-Perforated Grille (5 rows x 9 cols of Ø1.2mm acoustic holes)
    for row in range(5):
        for col in range(9):
            gx = -16.0 + col * 2.4 + (1.2 if row % 2 else 0.0)
            gy = 17.5 + row * 2.3
            if gx < 5.5:
                cuts.append(cyl_z(1.25, Z_FRONT_IN - 0.5, Z_FRONT_OUT + 0.5, gx, gy, segs=16))

    # 6. INMP441 MEMS Mic Acoustic Port (Ø1.8 mm through-hole + subtle outer chamfer)
    cuts.append(cyl_z(1.8, Z_FRONT_IN - 3.0, Z_FRONT_OUT + 0.5, mx, my, segs=24))
    cuts.append(m3d.Manifold.cylinder(0.8, 0.9, 1.5, 24).translate([mx, my, Z_FRONT_OUT - 0.7]))

    # 7. 5x Rectangular Diffused Light-Pipe Slots + 1x Round BT/SPK Mode LED Hole (with +0.15mm clearance)
    for x in LED_XS:
        cuts.append(extrude_rounded_box(4.45, 2.05, Z_FRONT_IN - 0.5, Z_FRONT_OUT + 0.5, 0.65, segs=8).translate([x, LED_Y, 0]))
    cuts.append(cyl_z(2.2, Z_FRONT_IN - 0.5, Z_FRONT_OUT + 0.5, MODE_LED_X, LED_Y, segs=24))

    # 8. Top-Right EC11 Shaft Upper Half-Notch + Top Power Switch Upper Clearance + Bottom USB-C Upper Notch
    cuts.append(m3d.Manifold.cylinder(6.0, 3.7, 3.7, 36).rotate([-90, 0, 0]).translate([EC11_X, OUT_H / 2.0 - 4.0, 0.0]))
    cuts.append(stadium_slot_y(7.4, 3.4, OUT_H / 2.0 - 4.0, OUT_H / 2.0 + 2.0, PWR_SW_X, 0.0, r=1.0))
    cuts.append(stadium_slot_y(USBC_W, USBC_H, -OUT_H / 2.0 - 2.0, -OUT_H / 2.0 + 4.0, 0.0, 0.0, r=1.5))

    for c in cuts:
        shell = shell - c

    return shell


# =============================================================================
# 4. Part 2: Rear Shell (02_rear_shell.stl)
#    Includes: Stepped Mating Lip, 4x M2 PCB Standoffs & Countersunk Holes,
#    Battery Retaining Ribs, USB-C / Power Switch / EC11 Notches, Lanyard Lug
# =============================================================================
def build_rear_shell():
    # Outer rear body from Z = -8.2 to split line Z = +0.8 with 0.8mm rear ergonomic chamfer
    outer = chamfered_rounded_slab(OUT_W, OUT_H, Z_REAR_OUT, Z_SPLIT, R_OUT, chamf_bot=0.8, chamf_top=0.0)

    # Stepped mating lip rising +1.15mm above split line (0.85mm thick, 0.1mm slip fit inside front rabbet!)
    lip_outer = extrude_rounded_box(IN_W + 1.65, IN_H + 1.65, Z_SPLIT - 0.2, Z_SPLIT + 1.10, R_IN + 0.82)
    lip_inner = extrude_rounded_box(IN_W + 0.05, IN_H + 0.05, Z_SPLIT - 0.5, Z_SPLIT + 1.50, R_IN + 0.02)
    lip = lip_outer - lip_inner

    # Top-left integrated reinforced lanyard lug lower half (Z = -3.6 to +0.8)
    lx, ly = LANYARD_POS
    lanyard_ring = cyl_z(LANYARD_OD, Z_SPLIT - 4.4, Z_SPLIT, lx, ly, segs=48)
    lanyard_bridge = m3d.Manifold.compose([
        cyl_z(LANYARD_OD, Z_SPLIT - 4.4, Z_SPLIT, lx, ly, segs=36),
        cyl_z(LANYARD_OD * 0.9, Z_SPLIT - 4.4, Z_SPLIT, -17.0, 29.8, segs=36),
    ]).hull()

    cavity = extrude_rounded_box(IN_W, IN_H, Z_REAR_IN, Z_SPLIT + 0.5, R_IN)
    shell = (outer - cavity) + lip + lanyard_ring + lanyard_bridge

    # Add 4x Corner PCB Support Standoffs (rising from rear inner floor -6.6 up to PCB underside -0.8)
    bosses = []
    for sx, sy in SCREW_COORDS:
        bosses.append(cyl_z(5.6, Z_REAR_IN - 0.2, Z_PCB_BOT, sx, sy, segs=32))
    shell = shell + m3d.Manifold.compose(bosses)

    # Add Subtle Battery Cradle Retaining Ribs on rear inner floor (for 25x30mm 600mAh LiPo centered at (-1.5, -16.0))
    rib_h = 2.0
    rib_z = Z_REAR_IN + rib_h / 2.0 - 0.1
    ribs = [
        box(1.2, 22.0, rib_h, -15.0, -16.0, rib_z),  # Left battery rib
        box(1.2, 22.0, rib_h,  12.0, -16.0, rib_z),  # Right battery rib
        box(18.0, 1.2, rib_h,  -1.5,  -0.2, rib_z),  # Top battery stop rib
    ]
    shell = shell + m3d.Manifold.compose(ribs)

    # --- SUBTRACT PRECISION CUTOUTS ---
    cuts = []

    # 1. 4x M2 Through-Holes + Outer Countersunk / Socket-Cap Pockets
    for sx, sy in SCREW_COORDS:
        cuts.append(cyl_z(M2_CLEAR_D, Z_REAR_OUT - 1.0, Z_PCB_BOT + 1.0, sx, sy, segs=28))
        cuts.append(cyl_z(M2_CBORE_D, Z_REAR_OUT - 0.5, Z_REAR_OUT + M2_CBORE_DEPTH, sx, sy, segs=32))

    # 2. Top-Left Lanyard Through-Hole (Ø4.4 mm)
    cuts.append(cyl_z(LANYARD_ID, Z_REAR_OUT - 1.0, Z_SPLIT + 1.0, lx, ly, segs=40))

    # 3. Bottom USB-C Cutout + Top Power Slide Switch + Top-Right EC11 Encoder Shaft Notch
    cuts.append(stadium_slot_y(USBC_W, USBC_H, -OUT_H / 2.0 - 2.0, -OUT_H / 2.0 + 4.0, 0.0, 0.0, r=1.5))
    cuts.append(stadium_slot_y(7.4, 3.4, OUT_H / 2.0 - 4.0, OUT_H / 2.0 + 2.0, PWR_SW_X, 0.0, r=1.0))
    cuts.append(m3d.Manifold.cylinder(6.0, 3.7, 3.7, 36).rotate([-90, 0, 0]).translate([EC11_X, OUT_H / 2.0 - 4.0, 0.0]))

    # 4. Subtle Bottom-Right Reset Pin-Hole (Ø1.6mm near GPIO0/EN)
    cuts.append(cyl_z(1.6, Z_REAR_OUT - 0.5, Z_REAR_IN + 0.5, 14.5, -24.0, segs=20))

    for c in cuts:
        shell = shell - c

    return shell


# =============================================================================
# 5. Part 3: Knurled EC11 Rotary Knob (03_knurled_knob_ec11.stl)
#    Ø11.5mm OD x 7.2mm tall, 32-flute 3D knurl, exact 6.15mm EC11 D-Shaft Bore
# =============================================================================
def build_ec11_knob():
    h = 7.2
    r_base = 5.75
    flutes = 32
    segs = flutes * 4
    pts = []
    for i in range(segs):
        a = (i / segs) * math.pi * 2.0
        r = r_base + 0.22 * math.sin(a * flutes)
        pts.append([math.cos(a) * r, math.sin(a) * r])

    # Core solid cylinder from Z=0 to Z=h-0.75 + chamfered top cap (all cleanly inside knurl valley r=5.53)
    bot_collar = m3d.Manifold.cylinder(0.8, 5.25, 5.48, 64)
    core_shaft = m3d.Manifold.cylinder(h - 1.3, 5.48, 5.48, 64).translate([0, 0, 0.6])
    top_cap = m3d.Manifold.cylinder(0.9, 5.48, 4.75, 64).translate([0, 0, h - 0.9])
    # Knurled outer sleeve cleanly seated between Z=0.75 and Z=h-0.85
    knurled = m3d.Manifold.extrude(m3d.CrossSection([np.array(pts)]), h - 1.6).translate([0, 0, 0.75])
    knob = bot_collar + core_shaft + top_cap + knurled

    # Exact Standard EC11 D-Shaft Blind Bore (Ø6.18mm cylinder intersected with flat D-key at X = +1.58mm)
    shaft_r = 6.18 / 2.0
    bore_depth = 5.4
    d_cyl = m3d.Manifold.cylinder(bore_depth + 0.6, shaft_r, shaft_r, 48).translate([0, 0, -0.4])
    flat_keep = box(10.0, 10.0, bore_depth + 1.2, -5.0 + 1.58, 0.0, bore_depth / 2.0)
    d_bore = d_cyl ^ flat_keep

    # Clean 0.35mm entry chamfer cone at bottom (overlaps into bore cleanly with zero coplanar seam)
    entry_cone = m3d.Manifold.cylinder(0.6, shaft_r + 0.38, shaft_r - 0.12, 48).translate([0, 0, -0.1])
    entry = entry_cone ^ box(10.0, 10.0, 2.0, -5.0 + 1.90, 0.0, 0.2)
    return knob - (d_bore + entry)


# =============================================================================
# 6. Part 4: 5+1 Diffused Light-Pipe Insert Bar (04_light_pipe_bar.stl)
#    Print in clear SLA resin or translucent PETG; snaps behind front shell!
# =============================================================================
def build_light_pipe_bar():
    # Thin optical carrier bar resting behind front wall (Z = +6.7 to +7.65)
    carrier = extrude_rounded_box(34.0, 3.2, Z_FRONT_IN - 1.0, Z_FRONT_IN - 0.05, 1.0).translate([0.2, LED_Y, 0])
    pipes = [carrier]
    # 5x rectangular light pipes protruding flush to front face (4.15 x 1.75 mm -> 0.15mm clearance/side!)
    for x in LED_XS:
        pipes.append(extrude_rounded_box(4.15, 1.75, Z_FRONT_IN - 0.3, Z_FRONT_OUT - 0.05, 0.55, segs=8).translate([x, LED_Y, 0]))
    # 1x round BT/SPK mode light pipe (Ø1.95 mm)
    pipes.append(cyl_z(1.95, Z_FRONT_IN - 0.3, Z_FRONT_OUT - 0.05, MODE_LED_X, LED_Y, segs=24))
    return m3d.Manifold.compose(pipes)


# =============================================================================
# 7. Export All Watertight Binary STLs & Run Automated Printability Audit
# =============================================================================
def export_part(mf, path, lay_flat_z=True):
    tm = manifold_to_trimesh(mf)
    if lay_flat_z:
        # Shift Z_min to 0.0 so part sits cleanly on the slicer build plate!
        tm.apply_translation([0, 0, -tm.bounds[0][2]])
    tm.export(path, file_type='stl')
    b = tm.bounds
    size = b[1] - b[0]
    print(f"Exported: {os.path.basename(path)}")
    print(f"  Size (mm) : {size[0]:.2f} x {size[1]:.2f} x {size[2]:.2f}")
    print(f"  Triangles : {len(tm.faces):,}")
    print(f"  Watertight: {tm.is_watertight} | Volume: {tm.volume / 1000.0:.2f} cm^3")
    assert tm.is_watertight, f"ERROR: {path} is NOT watertight!"
    return tm


def main():
    out_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stl")
    os.makedirs(out_dir, exist_ok=True)

    print("Building VibePod One Mini V1.0 Enclosure STLs...")
    front = build_front_shell()
    rear = build_rear_shell()
    knob = build_ec11_knob()
    pipes = build_light_pipe_bar()

    # For optimal printing orientation on build plate:
    # - Front shell: print face-down (rotate 180° around X so flat front face touches bed!)
    # - Rear shell: print back-down (already Z_REAR_OUT at bottom!)
    # - Knob: print flat top-down (rotate 180° around X) or bottom-down (already flat!)
    # - Light pipe bar: print carrier-down (already Z_FRONT_IN-1.0 at bottom!)
    export_part(front.rotate([180, 0, 0]), os.path.join(out_dir, "01_front_shell.stl"), lay_flat_z=True)
    export_part(rear,                       os.path.join(out_dir, "02_rear_shell.stl"), lay_flat_z=True)
    export_part(knob,                       os.path.join(out_dir, "03_knurled_knob_ec11.stl"), lay_flat_z=True)
    export_part(pipes,                      os.path.join(out_dir, "04_light_pipe_bar.stl"), lay_flat_z=True)

    # Full assembled reference (all 4 watertight parts in assembled orientation, 0.05mm visual seam gap)
    knob_mounted = knob.rotate([-90, 0, 0]).translate([EC11_X, OUT_H / 2.0 + 0.6, 0.0])
    assembled = m3d.Manifold.compose([
        front.translate([0, 0, 0.04]),
        rear,
        pipes.translate([0, 0, 0.04]),
        knob_mounted,
    ])
    export_part(assembled, os.path.join(out_dir, "00_assembled_reference.stl"), lay_flat_z=False)

    print("\nALL STL FILES GENERATED AND VERIFIED 100% WATERTIGHT!")


if __name__ == "__main__":
    main()
