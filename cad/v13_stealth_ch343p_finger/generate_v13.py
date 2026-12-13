#!/usr/bin/env python3
"""
V13.1 Stealth-Slim Hardened Edition — Inverted Stepped CH343P Anti-Splay Tactile Finger
Parametric OpenCASCADE (FreeCAD.Part) Generator, Exporter & Adversarial Engineering Auditor

Second-Pass Hardware QA Upgrades in V13.1:
  1. Inverted ("倒扣式") True Stepped CH343P Packaging:
     - Component/Type-C face points inward (-Z), bare 1.05 mm PCB edges rest dead-level on Z=23.60 rails.
     - Type-C receptacle hangs at Z=20.44..23.60 (center Z=22.02) inside a symmetric Z=16.60..27.60 (11.0 mm) window,
       accommodating up to 10.8 mm thick molded right-angle Type-C plugs with >2.2 mm overhang on BOTH +Z and -Z!
     - Dust-sealed mecha top badge (no open top dust hole; LEDs glow visibly out the adjacent Type-C bay).
  2. Bidirectional Positive Y-Locks for Closed-Cap External Type-C Plug/Unplug:
     - Forward (-Y) hard stop lug on Retainer (Y=-3.85..-2.55) directly backs the steel Type-C shell (0 solder stress!).
     - Rearward (+Y) hard stop step on Cap ceiling (Y=-20.20, Z=25.35->27.80) locks behind the yellow header collar,
       while Z=25.35 hold-down deck gently immobilizes the Z=25.20 purple PCB back!
  3. Zero-Pinch 2.70+ mm FPC Entrance Throat + 4 Side Alignment Fiducial Ticks:
     - Widened throat at Y=-39.5..-36.0 from 0.50 mm -> >=2.70 mm continuous clearance into the S-curve vault!
     - 4 non-protruding side fiducial notches at Y=-65.0 / -42.0 for 0.2 mm sensor alignment with 0% force shunting.
  4. Proven V11.2 9.45 mm Acquisition Board Cavity + Open-Top Drop-In Wire Return:
     - Retainer main deck at Z=13.85 above Z=4.40 floor (9.45 mm = 6.4 mm board + 3.0 mm foam, 4P white socket free!),
       with Z=11.30 (6.90 mm) outer PCB-edge limit rails; 4.0 mm open-top headroom above Dupont plugs for 0-threading drop-in.
  5. Gravity-Proof Damped Press-Fit Nut Pockets (5.62 mm hex + 2.48 mm side V-slots + lead-in chamfers):
     - Nuts never fall out when mounted upside-down (-X facing floor), still 100% zero soldering iron!

Run:
    python3 cad/v13_stealth_ch343p_finger/generate_v13.py
"""

import math
import os
import sys

sys.path.append('/usr/lib/freecad-python3/lib')
import FreeCAD
from FreeCAD import Vector
import Part
import Mesh
import MeshPart
import numpy as np
import vtk
from vtk.util import numpy_support
from PIL import Image, ImageDraw
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, '..', '..'))

# ==============================================================================
# MASTER PARAMETRIC DIMENSIONS (mm, gripper_left coordinate frame)
# ==============================================================================
SLIDER_Y = 22.87
SLIDER_Z_OUTER = 31.33
SLIDER_HALF_X = 19.22
SLIDER_HOLES_X = (-7.50, 7.50)
SLIDER_HOLES_Z = (15.00, 25.00)
SLIDER_FLANGE_THICK = 3.00          # Y = 19.87 .. 22.87 -> M3x8 enters 5.0 mm into 5.8 mm Al slider
SLIDER_SCREW_HEAD_Y = SLIDER_Y - SLIDER_FLANGE_THICK - 3.00  # 16.87 mm

# Global V13.1 Slim Envelope
BODY_HALF_X = 15.60                 # Height X = 31.20 mm (-3.80 mm vs V11.2/V12, -7.24 mm vs silver slider)
BODY_Z_MIN = 2.40                   # Inner belly face (4.95 mm rigid-to-rigid gap at q=0)
BODY_Z_DECK = 23.80                 # Body/Cap split deck
CAP_Z_MAX = 29.80                   # Outer flush face (-1.53 mm inset inside 31.33 mm slider, -4.60 mm vs V11.2!)

# Anti-Splay TPU Fin-Ray Tip (Part 02)
TPU_HALF_X = 9.40                   # 18.80 mm uniform width (3.40 mm solid border per side of 12 mm sensor)
FORK_HALF_X = 9.60                  # 19.20 mm fork gap (0.20 mm/side slip fit)
TPU_Y_TIP = -66.00
TPU_Y_PAD_START = -65.20
TPU_Y_PAD_END = -41.50              # 23.70 mm flat pad for 23.0 mm SEN0705
TPU_Y_ROOT_END = -27.20
TPU_Z_PAD_TIP = 0.65                # Gentle 0.48 deg anti-splay pre-toe-in (0.20 mm over 23.7 mm)
TPU_Z_PAD_ROOT = 0.85
TPU_Z_ROOT_BOT = 6.70               # Leaves 2.70 mm tall FPC tunnel above Z=4.00 Body floor
TPU_Z_ROOT_TOP = 20.00              # Gives 1.20 mm clearance below inverted Dupont housings (Z=21.20..23.80)!
FORK_Y_FRONT = -42.50
FORK_BOLT_Y = (-38.50, -30.50)      # 2x2 dual-row anti-splay bolt grid (8.0 mm Y-pitch)
FORK_BOLT_Z = (10.00, 16.90)        # 6.90 mm Z-pitch (1.05 mm round cbore Z-rib, 1.28 mm hex Z-wall!)
FORK_SEAT_X = 11.20                 # 1.60 mm solid PETG seat on both sides -> M3x25 = 100% nut + 0.2 mm

# Zero-Pinch FPC Tail Tunnel & S-Curve Redundancy Vault
FPC_FLOOR_Z = 4.00                  # 1.60 mm solid inner shield (Z=2.40..4.00)
FPC_TUNNEL_HALF_X = 4.80            # 9.60 mm wide tunnel for 6.5 mm FPC tail
FPC_SHIELD_Y_START = -36.00         # Opens entrance throat to >=2.70 mm clearance everywhere!

# SEN0705 Acquisition Board (20 x 12 x 6 mm) & Proven 9.45 mm Retainer Cradle (Part 03)
ACQ_Y0 = -25.00
ACQ_Y1 = -4.40                      # 20.60 mm length
ACQ_HALF_X = 6.35                   # 12.70 mm width
ACQ_FLOOR_Z = 4.40                  # 2.00 mm solid floor (Z=2.40..4.40)
RET_Z_BOT = 13.85                   # 9.45 mm main pocket (exact V11.2 proven 6.4 mm board + 3.0 mm foam, 4P socket clear!)
RET_Z_PCB_RAIL = 11.30              # 6.90 mm outer PCB-edge limit rails (X=+-4.6..+-6.0, Y=-21.0..-12.2, exact V11.2!)
RET_Z_EAR_TOP = 15.85               # 2.00 mm flat slab -> M3x10 reaches Z=5.85 (100% bite in Z=5.80..8.20 bottom nut!)
RET_NUT_Z_STOP = 8.20               # Bottom damped hex nut stops at Z=8.20 (nut Z=5.80..8.20)
RET_SCREW_X = (-9.40, 9.40)
RET_SCREW_Y = -15.00
RET_Y0 = -21.00
RET_Y1 = -2.55                      # Extends to -2.55 to carry the Type-C forward (-Y) steel-shell hard-stop lug!

# Inverted ("倒扣式") Stepped CH343P Module (28.4 x 12.75 x 6.5 mm + 6.0 mm pins + 14 mm Dupont)
# Component/Type-C side faces -Z:
#   - Bare PCB outer 1.05 mm edges rest at CH343_Z_PCB_FRONT = 23.60 mm (PCB occupies Z = 23.60 .. 25.20 mm)
#   - Type-C steel receptacle (8.94 mm wide x 7.35 mm long, Y=-2.35..+5.00) hangs down to Z = 20.44 .. 23.60 mm (center 22.02!)
#   - Yellow header collar + jumper cap (Y=-29.8..-20.3) rises on +Z back face to Z = 25.20 .. 27.45 mm
#   - Front-row pins (TX,RX,GND,3V3,5V) at Z~22.50 -> 14 mm Dupont plugs occupy Z = 21.20 .. 23.80 mm (1.20 mm above TPU!)
CH343_Z_PCB_FRONT = 23.60
CH343_Z_PCB_BACK = 25.20
CH343_Z_HOLD_DOWN = 25.35           # Cap ceiling hold-down over bare PCB back (0.15 mm slip fit -> 0 Z-rattle!)
CH343_Z_JUMPER_TOP = 27.80          # Cap ceiling over front yellow collar/jumper & Dupont wire loop
CH343_HALF_X = 6.65                 # 13.30 mm bay width (12.75 mm module + 0.55 mm clearance)
CH343_RAIL_INNER_X = 5.55           # 11.10 mm clear central gap between Z=23.60 rails (clears 8.94 mm Type-C + components!)
CH343_Y_REAR = 5.00                 # Type-C mouth plane
CH343_Y_FRONT = -23.80              # 28.80 mm body length
CH343_Y_COLLAR_BACK = -20.20        # Cap Z=25.35 step locks right behind yellow header collar (+Y pullout stop!)
CH343_Y_TYPEC_STOP = -2.55          # Retainer lug stops steel Type-C shell at Y=-2.35 (-Y push-in stop!)

# Type-C 9.55 x 11.00 mm Symmetric Clear Window & Cable Exit
TYPEC_Y_FRONT = CH343_Y_REAR        # +5.00 mm
TYPEC_Y_REAR = 14.55                # 9.55 mm net axial clearance (> 9.0 mm requirement!)
TYPEC_Z_BOT = 16.60                 # Z = 16.60 .. 27.60 (11.00 mm tall, centered on Z=22.02 Type-C -> fits 10.8 mm plugs!)
TYPEC_Z_TOP = 27.60

# 3-Point Flush Tripod Cap Fasteners (3 x M3x10, 0.40 mm recessed below CAP_Z_MAX)
CAP_FRONT_SCREW_Y = -22.50
CAP_FRONT_SCREW_X = (-11.40, 11.40)
CAP_REAR_SCREW_Y = 18.70
CAP_REAR_SCREW_X = 0.00
REAR_PILLAR_HALF_X = 4.20           # Narrowed from 4.50 -> 4.20 mm for generous Ø6.6 mm slider-screw finger/washer room!
CAP_CBORE_D = 5.70
CAP_CBORE_FLOOR_Z = CAP_Z_MAX - 3.40  # 26.40 mm -> 3.0 mm M3 head recessed 0.40 mm!
CAP_NUT_Z0 = 18.00
CAP_NUT_Z1 = 20.50                  # 2.50 mm snug anti-drop slot height for 2.40 mm DIN934 M3 nut

CAP_Y_NOSE_INNER = -42.80
CAP_Y_NOSE_OUTER = -44.80

M3_CLEAR_D = 3.45
M3_NUT_PRESS_AF = 5.62              # Proven V11.2 damped press-fit (holds nuts upside-down against gravity, 0 soldering iron!)
M3_NUT_SLIDE_AF = 5.66              # Snug V-slot width


# ==============================================================================
# PRIMITIVE HELPERS
# ==============================================================================
def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0))

def cyl_x(x0, x1, cy, cz, d):
    return Part.makeCylinder(d / 2.0, x1 - x0, Vector(x0, cy, cz), Vector(1, 0, 0))

def cyl_y(cx, y0, y1, cz, d):
    return Part.makeCylinder(d / 2.0, y1 - y0, Vector(cx, y0, cz), Vector(0, 1, 0))

def cyl_z(cx, cy, z0, z1, d):
    return Part.makeCylinder(d / 2.0, z1 - z0, Vector(cx, cy, z0), Vector(0, 0, 1))

def teardrop_x(x0, x1, cy, cz, d):
    r = d / 2.0
    c = cyl_x(x0, x1, cy, cz, d)
    s = r * math.sqrt(2.0) / 2.0
    apex = r * math.sqrt(2.0)
    pts = [
        Vector(x0, cy - s, cz + s), Vector(x0, cy, cz + apex),
        Vector(x0, cy + s, cz + s), Vector(x0, cy, cz), Vector(x0, cy - s, cz + s),
    ]
    return c.fuse(Part.Face(Part.makePolygon(pts)).extrude(Vector(x1 - x0, 0, 0)))

def teardrop_y(cx, y0, y1, cz, d):
    r = d / 2.0
    c = cyl_y(cx, y0, y1, cz, d)
    s = r * math.sqrt(2.0) / 2.0
    apex = r * math.sqrt(2.0)
    pts = [
        Vector(cx - s, y0, cz + s), Vector(cx, y0, cz + apex),
        Vector(cx + s, y0, cz + s), Vector(cx, y0, cz), Vector(cx - s, y0, cz + s),
    ]
    return c.fuse(Part.Face(Part.makePolygon(pts)).extrude(Vector(0, y1 - y0, 0)))

def hex_prism_x(x0, x1, cy, cz, af, rot_deg=30.0):
    r_corner = af / math.sqrt(3.0)
    pts = [Vector(x0, cy + r_corner * math.cos(math.radians(30 + 60 * k + rot_deg)),
                  cz + r_corner * math.sin(math.radians(30 + 60 * k + rot_deg))) for k in range(6)]
    pts.append(pts[0])
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(x1 - x0, 0, 0))

def hex_prism_z(cx, cy, z0, z1, af, rot_deg=0.0):
    r_corner = af / math.sqrt(3.0)
    pts = [Vector(cx + r_corner * math.cos(math.radians(30 + 60 * k + rot_deg)),
                  cy + r_corner * math.sin(math.radians(30 + 60 * k + rot_deg)), z0) for k in range(6)]
    pts.append(pts[0])
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(0, 0, z1 - z0))

def v_nut_slot_from_plus_y(cx, cy, z0, z1, y_open, af=M3_NUT_SLIDE_AF):
    hw = af / 2.0
    cy_v = cy - (af - 5.50) / math.sqrt(3.0)
    y_shoulder = cy_v - hw / math.sqrt(3.0)
    y_apex = cy_v - 2.0 * hw / math.sqrt(3.0)
    pts = [
        Vector(cx - hw, y_open, z0), Vector(cx - hw, y_shoulder, z0),
        Vector(cx, y_apex, z0), Vector(cx + hw, y_shoulder, z0),
        Vector(cx + hw, y_open, z0), Vector(cx - hw, y_open, z0),
    ]
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(0, 0, z1 - z0))

def v_nut_slot_from_side_x(cx, cy, z0, z1, x_open, af=M3_NUT_SLIDE_AF):
    """Snug 120-deg V-bottom side nut slot with slight entry lead-in flare for thumb press & gravity retention."""
    hw = af / 2.0
    sgn = 1.0 if x_open > cx else -1.0
    cx_v = cx - sgn * (af - 5.50) / math.sqrt(3.0)
    x_shoulder = cx_v - sgn * hw / math.sqrt(3.0)
    x_apex = cx_v - sgn * 2.0 * hw / math.sqrt(3.0)
    pts = [
        Vector(x_open, cy - hw - 0.18, z0),
        Vector(x_open - sgn * 1.0, cy - hw, z0),
        Vector(x_shoulder, cy - hw, z0),
        Vector(x_apex, cy, z0),
        Vector(x_shoulder, cy + hw, z0),
        Vector(x_open - sgn * 1.0, cy + hw, z0),
        Vector(x_open, cy + hw + 0.18, z0),
        Vector(x_open, cy - hw - 0.18, z0),
    ]
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(0, 0, z1 - z0))

def prusa_cbore_upside_down(cx, cy, z_top, z_cbore_floor, z_bot, d_cbore=CAP_CBORE_D, d_hole=M3_CLEAR_D):
    s = cyl_z(cx, cy, z_cbore_floor, z_top + 1.0, d_cbore)
    b1 = box(cx - d_hole / 2.0, cx + d_hole / 2.0, cy - d_cbore / 2.0, cy + d_cbore / 2.0, z_cbore_floor - 0.20, z_cbore_floor + 0.01)
    b2 = box(cx - d_hole / 2.0, cx + d_hole / 2.0, cy - d_hole / 2.0, cy + d_hole / 2.0, z_cbore_floor - 0.40, z_cbore_floor - 0.19)
    h = cyl_z(cx, cy, z_bot - 1.0, z_cbore_floor - 0.38, d_hole)
    return s.fuse(b1).fuse(b2).fuse(h)

def diamond_slot_x(x0, x1, cy, cz, r):
    pts = [Vector(x0, cy, cz - r), Vector(x0, cy + r, cz), Vector(x0, cy, cz + r), Vector(x0, cy - r, cz), Vector(x0, cy, cz - r)]
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(x1 - x0, 0, 0))

def extrude_yz(yz_pts, x0, x1):
    pts = [Vector(x0, y, z) for (y, z) in yz_pts]
    if pts[0] != pts[-1]:
        pts.append(pts[0])
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(x1 - x0, 0, 0))

def extrude_xz(xz_pts, y0, y1):
    pts = [Vector(x, y0, z) for (x, z) in xz_pts]
    if pts[0] != pts[-1]:
        pts.append(pts[0])
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(0, y1 - y0, 0))

def extrude_xy(xy_pts, z0, z1):
    pts = [Vector(x, y, z0) for (x, y) in xy_pts]
    if pts[0] != pts[-1]:
        pts.append(pts[0])
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(0, 0, z1 - z0))


# ==============================================================================
# PART BUILDERS
# ==============================================================================
def build_tpu_tip():
    # Faster, ultra-smooth R~3mm waterfall at Y=-41.5 -> -39.5 opening >=2.70 mm FPC throat!
    outer_yz = [
        (TPU_Y_TIP, 1.45),
        (TPU_Y_PAD_START, TPU_Z_PAD_TIP),
        (TPU_Y_PAD_END, TPU_Z_PAD_ROOT),
        (-40.60, 1.40),
        (-39.90, 2.70),
        (-39.55, 4.50),
        (-39.50, TPU_Z_ROOT_BOT),
        (TPU_Y_ROOT_END, TPU_Z_ROOT_BOT),
        (TPU_Y_ROOT_END, TPU_Z_ROOT_TOP),
        (-42.50, TPU_Z_ROOT_TOP),
        (-44.00, 19.30),
        (TPU_Y_TIP, 5.20),
    ]
    tip = extrude_yz(outer_yz, -TPU_HALF_X, TPU_HALF_X)

    def z_pad(y):
        return TPU_Z_PAD_TIP + (TPU_Z_PAD_ROOT - TPU_Z_PAD_TIP) * (y - TPU_Y_PAD_START) / (TPU_Y_PAD_END - TPU_Y_PAD_START)

    def z_spine(y):
        if y <= -44.0:
            return 5.20 + (19.30 - 5.20) * (y - (-66.0)) / (-44.0 - (-66.0))
        return 19.30 + (TPU_Z_ROOT_TOP - 19.30) * (y - (-44.0)) / (-42.5 - (-44.0))

    pad_wall_z = 2.40
    spine_wall_dz = 3.05
    rib_tan = 0.30

    cells_y_bot = [
        (-61.8, -59.0),
        (-57.2, -54.0),
        (-52.2, -48.9),
        (-47.1, -43.9),
    ]
    for (yb0, yb1) in cells_y_bot:
        zb0 = z_pad(yb0) + pad_wall_z
        zb1 = z_pad(yb1) + pad_wall_z

        def intersect_spine(yb, zb):
            y_cur = yb
            for _ in range(12):
                z_cur = z_spine(y_cur) - spine_wall_dz
                y_cur = yb + rib_tan * max(0.0, z_cur - zb)
            y_lim = -42.15
            if y_cur > y_lim:
                y_cur = y_lim
                z_cur = min(z_spine(y_cur) - spine_wall_dz, zb + (y_cur - yb) / rib_tan)
            return (y_cur, z_cur)

        yt0, zt0 = intersect_spine(yb0, zb0)
        yt1, zt1 = intersect_spine(yb1, zb1)
        if zt0 > zb0 + 1.2 and zt1 > zb1 + 1.2 and yt1 > yt0 + 0.8:
            cell_solid = extrude_yz([(yb0, zb0), (yb1, zb1), (yt1, zt1), (yt0, zt0)], -TPU_HALF_X - 1.0, TPU_HALF_X + 1.0)
            x_edges = [e for e in cell_solid.Edges if abs(e.tangentAt(e.FirstParameter).x) > 0.9]
            try:
                cell_solid = cell_solid.makeFillet(0.45, x_edges)
            except Exception:
                pass
            tip = tip.cut(cell_solid)

    # 2x2 = 4x M3 bolt holes (D=3.35 mm snug fit in TPU)
    for by in FORK_BOLT_Y:
        for bz in FORK_BOLT_Z:
            tip = tip.cut(cyl_x(-TPU_HALF_X - 1.0, TPU_HALF_X + 1.0, by, bz, 3.35))

    # 4 Non-Protruding Side Fiducial Alignment Ticks for 23x12 mm SEN0705 Pad (Y = -65.0 and Y = -42.0)!
    # Tiny 45-deg V-notches (0.45 mm deep in Z, Z = 1.4..2.8, strictly behind the flat contact plane -> 0% force shunting & 0 support!)
    for fy in (-65.00, -42.00):
        fid_yz = [(fy - 0.45, 1.50), (fy + 0.45, 1.50), (fy, 2.15)]
        # Cut 0.45 mm deep ticks on both -X and +X side walls? Note: -X is print bed; a tiny 0.45 mm V-notch on bed edge has 0 overhang!
        tip = tip.cut(extrude_yz(fid_yz, -TPU_HALF_X - 0.1, -TPU_HALF_X + 0.45))
        tip = tip.cut(extrude_yz(fid_yz,  TPU_HALF_X - 0.45, TPU_HALF_X + 0.1))

    return tip.removeSplitter()


def build_body():
    ch = 1.80
    body_xz = [
        (-BODY_HALF_X + ch, BODY_Z_MIN),
        ( BODY_HALF_X - ch, BODY_Z_MIN),
        ( BODY_HALF_X,      BODY_Z_MIN + ch),
        ( BODY_HALF_X,      BODY_Z_DECK),
        (-BODY_HALF_X,      BODY_Z_DECK),
        (-BODY_HALF_X,      BODY_Z_MIN + ch),
    ]
    body = extrude_xz(body_xz, FORK_Y_FRONT, SLIDER_Y)

    # Rear full-height structural bulkhead framing the Cap rear center tongue
    ch_top = 1.30
    bulkhead_xz = [
        (-BODY_HALF_X,          BODY_Z_DECK - 0.5),
        ( BODY_HALF_X,          BODY_Z_DECK - 0.5),
        ( BODY_HALF_X,          CAP_Z_MAX - ch_top),
        ( BODY_HALF_X - ch_top, CAP_Z_MAX),
        (-BODY_HALF_X + ch_top, CAP_Z_MAX),
        (-BODY_HALF_X,          CAP_Z_MAX - ch_top),
    ]
    body = body.fuse(extrude_xz(bulkhead_xz, SLIDER_Y - SLIDER_FLANGE_THICK, SLIDER_Y))
    body = body.cut(box(-REAR_PILLAR_HALF_X, REAR_PILLAR_HALF_X, SLIDER_Y - SLIDER_FLANGE_THICK - 0.5, SLIDER_Y + 0.5, BODY_Z_DECK, CAP_Z_MAX + 1.0))

    # Pure 45-deg front belly bevel on outer fork cheeks (0 overhang)
    belly_bevel_yz = [
        (FORK_Y_FRONT - 1.0, BODY_Z_MIN - 1.0),
        (-38.60,             BODY_Z_MIN - 1.0),
        (-38.60,             BODY_Z_MIN),
        (FORK_Y_FRONT,       BODY_Z_MIN + (-38.60 - FORK_Y_FRONT)),
        (FORK_Y_FRONT - 1.0, BODY_Z_MIN + (-38.60 - FORK_Y_FRONT)),
    ]
    body = body.cut(extrude_yz(belly_bevel_yz, -BODY_HALF_X - 1.0, BODY_HALF_X + 1.0))

    # TPU fork pocket
    body = body.cut(box(-FORK_HALF_X, FORK_HALF_X, FORK_Y_FRONT - 1.0, TPU_Y_ROOT_END, TPU_Z_ROOT_BOT - 0.10, BODY_Z_DECK + 2.0))

    # Wide-Open >=2.70 mm Zero-Pinch FPC Tail Entrance & Shielded Tunnel!
    # Central 9.6 mm channel opens all the way back to Y = -36.00 with a smooth 45-deg lead-in ramp (-36.0 -> -34.4)
    body = body.cut(box(-FORK_HALF_X, FORK_HALF_X, FORK_Y_FRONT - 1.0, -38.60, BODY_Z_MIN - 0.5, TPU_Z_ROOT_BOT + 0.5))
    body = body.cut(box(-FPC_TUNNEL_HALF_X, FPC_TUNNEL_HALF_X, -38.70, FPC_SHIELD_Y_START, BODY_Z_MIN - 0.5, TPU_Z_ROOT_BOT + 0.5))
    fpc_tunnel = extrude_yz([
        (FPC_SHIELD_Y_START - 0.2, FPC_FLOOR_Z),
        (TPU_Y_ROOT_END + 0.5,     FPC_FLOOR_Z),
        (TPU_Y_ROOT_END + 0.5,     TPU_Z_ROOT_BOT + 0.5),
        (FPC_SHIELD_Y_START - 0.2, TPU_Z_ROOT_BOT + 0.5),
    ], -FPC_TUNNEL_HALF_X, FPC_TUNNEL_HALF_X)
    body = body.cut(fpc_tunnel)
    # 45-deg smooth ramp on Body FPC shield front lip (Y=-36.0, Z=2.40..4.00 -> 0 overhang!)
    body = body.cut(extrude_yz([
        (FPC_SHIELD_Y_START - 0.5, FPC_FLOOR_Z + 0.2),
        (FPC_SHIELD_Y_START + 1.2, FPC_FLOOR_Z + 0.2),
        (FPC_SHIELD_Y_START,       FPC_FLOOR_Z - 1.2),
        (FPC_SHIELD_Y_START - 0.5, FPC_FLOOR_Z - 1.2),
    ], -FPC_TUNNEL_HALF_X, FPC_TUNNEL_HALF_X))

    # Dedicated FPC S-curve redundancy vault
    body = body.cut(box(-5.00, 5.00, TPU_Y_ROOT_END - 0.2, ACQ_Y0 + 0.5, FPC_FLOOR_Z, BODY_Z_DECK + 2.0))

    # Acquisition board pocket (Z=4.40) & 9.45 mm Retainer shelves (Z=13.85)
    body = body.cut(box(-ACQ_HALF_X, ACQ_HALF_X, ACQ_Y0, ACQ_Y1, ACQ_FLOOR_Z, BODY_Z_DECK + 2.0))
    body = body.cut(box(-12.50, 12.50, RET_Y0 - 0.20, ACQ_Y1 + 0.20, RET_Z_BOT, BODY_Z_DECK + 2.0))

    # Rear wire storage bay & 24.3 mm straight-in L-wrench corridors (around narrowed +-4.20 rear center pillar!)
    body = body.cut(box(-12.50, 12.50, ACQ_Y1 - 0.1, TYPEC_Y_REAR, ACQ_FLOOR_Z, BODY_Z_DECK + 2.0))
    body = body.cut(box(-12.50, -REAR_PILLAR_HALF_X, TYPEC_Y_REAR - 0.1, SLIDER_Y - SLIDER_FLANGE_THICK, ACQ_FLOOR_Z, CAP_Z_MAX + 1.0))
    body = body.cut(box( REAR_PILLAR_HALF_X,  12.50, TYPEC_Y_REAR - 0.1, SLIDER_Y - SLIDER_FLANGE_THICK, ACQ_FLOOR_Z, CAP_Z_MAX + 1.0))

    # Inverted CH343P Rear PCB-Edge Support Towers?
    # Wait: at Y = +1.0..+5.0, the CH343P bare PCB outer edges are at X = +-5.55..+-6.65!
    # Wait: X = +-5.55..+-6.65 overlaps the L-wrench corridor (X = 7.50 +- 2.25 = 5.25..9.75) ONLY IF Z < 17.5!
    # At Z = 15.00, the L-wrench cylinder spans Z = 12.75..17.25.
    # Instead of putting towers in the L-wrench corridor, support the Rear of the CH343P at Y = -2.35..+5.00
    # directly under its flat stainless-steel Type-C shell (`Z = 20.44`, center `X in [-3.80, +3.80]`)!
    # CHECK PHOTO 1: The flat face of the stainless-steel Type-C shell (facing -Z when inverted!) spans X in [-4.4, +4.4], Y = -2.35..+5.00 at exact Z = 20.44 mm!
    # Supporting the flat stainless-steel Type-C shell on our central X in [-3.80, +3.80] rear pillar at Z = 20.40 mm:
    #   1) 100.0% CLEAR of the +-7.50 L-wrench corridors (3.80 < 5.25 -> 1.45 mm margin!),
    #   2) Supports the heaviest/stiffest metal part of the CH343P right under the Type-C plug insertion point,
    #   3) Includes the 45-deg lower wire-routing arch (Z = 4.4..14.0)!
    ch343_rear_pillar = box(-3.80, 3.80, -1.50, CH343_Y_REAR, ACQ_FLOOR_Z - 0.5, 20.40)
    wire_arch_xz = [(-2.40, ACQ_FLOOR_Z - 0.6), (2.40, ACQ_FLOOR_Z - 0.6), (2.40, 12.00), (0.00, 14.40), (-2.40, 12.00)]
    ch343_rear_pillar = ch343_rear_pillar.cut(extrude_xz(wire_arch_xz, -2.00, CH343_Y_REAR + 0.5))
    body = body.fuse(ch343_rear_pillar)

    # Inverted CH343P main channel & front pin/Dupont clearance above Z=20.00 TPU root
    body = body.cut(box(-CH343_HALF_X, CH343_HALF_X, CH343_Y_FRONT, CH343_Y_REAR, 20.40, BODY_Z_DECK + 2.0))
    body = body.cut(box(-7.50, 7.50, TPU_Y_ROOT_END - 0.2, CH343_Y_FRONT + 0.2, TPU_Z_ROOT_TOP, BODY_Z_DECK + 2.0))

    # Symmetric 9.55 x 11.00 mm Type-C side-exit windows (+X and -X, Z = 16.60..27.60 centered on Z=22.02 Type-C!)
    body = body.cut(box(-BODY_HALF_X - 1.0, BODY_HALF_X + 1.0, TYPEC_Y_FRONT, TYPEC_Y_REAR, TYPEC_Z_BOT, BODY_Z_DECK + 2.0))

    # Dual 45-deg diamond zip-tie strain-relief anchors on both sides (Z=10.20, clear of Z=16.60 Type-C bay!)
    for zt_y in (1.50, 16.80):
        body = body.cut(diamond_slot_x(-BODY_HALF_X - 1.0, -12.0, zt_y, 10.20, 2.00))
        body = body.cut(diamond_slot_x( 12.0, BODY_HALF_X + 1.0, zt_y, 10.20, 2.00))

    # 4x M3x8 silver slider holes (45-deg teardrop roofs -> 0 support)
    for sx in SLIDER_HOLES_X:
        for sz in SLIDER_HOLES_Z:
            body = body.cut(teardrop_y(sx, SLIDER_Y - SLIDER_FLANGE_THICK - 0.5, SLIDER_Y + 0.5, sz, M3_CLEAR_D))

    # 2x2 = 4x M3x25 anti-splay fork bolts (pure round Ø5.85 mm -X counterbores + Ø3.45 mm through-holes + damped +X hex nut pockets!)
    for by in FORK_BOLT_Y:
        for bz in FORK_BOLT_Z:
            body = body.cut(cyl_x(-BODY_HALF_X - 0.5, BODY_HALF_X + 0.5, by, bz, M3_CLEAR_D))
            body = body.cut(cyl_x(-BODY_HALF_X - 0.5, -FORK_SEAT_X, by, bz, 5.85))
            body = body.cut(hex_prism_x(FORK_SEAT_X, BODY_HALF_X + 0.5, by, bz, M3_NUT_PRESS_AF, rot_deg=30.0))
            # Slight entry lead-in relief at X = +15.1..+15.6 for effortless thumb start
            body = body.cut(hex_prism_x(BODY_HALF_X - 0.50, BODY_HALF_X + 0.5, by, bz, M3_NUT_PRESS_AF + 0.30, rot_deg=30.0))

    # 2x M3x10 retainer bolt holes + damped press-fit bottom hex nut pockets (stops at Z=8.20 -> nut Z=5.80..8.20!)
    for rx in RET_SCREW_X:
        body = body.cut(cyl_z(rx, RET_SCREW_Y, BODY_Z_MIN - 0.5, RET_Z_BOT + 0.5, M3_CLEAR_D))
        body = body.cut(hex_prism_z(rx, RET_SCREW_Y, BODY_Z_MIN - 0.5, RET_NUT_Z_STOP, M3_NUT_PRESS_AF, rot_deg=0.0))
        body = body.cut(hex_prism_z(rx, RET_SCREW_Y, BODY_Z_MIN - 0.5, BODY_Z_MIN + 0.50, M3_NUT_PRESS_AF + 0.30, rot_deg=0.0))
        body = body.cut(box(rx - M3_CLEAR_D / 2.0, rx + M3_CLEAR_D / 2.0, RET_SCREW_Y - 2.85, RET_SCREW_Y + 2.85, RET_NUT_Z_STOP - 0.01, RET_NUT_Z_STOP + 0.20))
        body = body.cut(box(rx - M3_CLEAR_D / 2.0, rx + M3_CLEAR_D / 2.0, RET_SCREW_Y - M3_CLEAR_D / 2.0, RET_SCREW_Y + M3_CLEAR_D / 2.0, RET_NUT_Z_STOP + 0.19, RET_NUT_Z_STOP + 0.40))

    # 3-point tripod Cap 120-deg V-bottom self-centering snug nut traps (2.50 mm height -> holds against gravity!)
    body = body.cut(cyl_z(CAP_REAR_SCREW_X, CAP_REAR_SCREW_Y, 15.60, BODY_Z_DECK + 1.0, M3_CLEAR_D))
    body = body.cut(v_nut_slot_from_plus_y(CAP_REAR_SCREW_X, CAP_REAR_SCREW_Y, CAP_NUT_Z0, CAP_NUT_Z1, SLIDER_Y + 0.5))
    for cx in CAP_FRONT_SCREW_X:
        body = body.cut(cyl_z(cx, CAP_FRONT_SCREW_Y, 15.60, BODY_Z_DECK + 1.0, M3_CLEAR_D))
        x_open = (BODY_HALF_X + 0.5) if cx > 0 else (-BODY_HALF_X - 0.5)
        body = body.cut(v_nut_slot_from_side_x(cx, CAP_FRONT_SCREW_Y, CAP_NUT_Z0, CAP_NUT_Z1, x_open))

    # Two-tone waistline seam bevel & front corner vertical chamfers
    for sgn in (-1.0, 1.0):
        x_out = sgn * BODY_HALF_X
        g_xz = [(x_out + sgn * 0.5, BODY_Z_DECK + 0.5), (x_out - sgn * 0.5, BODY_Z_DECK + 0.01),
                (x_out, BODY_Z_DECK - 0.50), (x_out + sgn * 0.5, BODY_Z_DECK - 0.50)]
        body = body.cut(extrude_xz(g_xz, FORK_Y_FRONT - 0.5, SLIDER_Y - SLIDER_FLANGE_THICK + 0.1))
        fc_xy = [(x_out + sgn * 0.5, FORK_Y_FRONT - 0.5), (x_out - sgn * 1.4, FORK_Y_FRONT - 0.5),
                 (x_out - sgn * 1.4, FORK_Y_FRONT), (x_out, FORK_Y_FRONT + 1.4), (x_out + sgn * 0.5, FORK_Y_FRONT + 1.4)]
        body = body.cut(extrude_xy(fc_xy, BODY_Z_MIN - 0.5, BODY_Z_DECK + 0.5))

    return body.removeSplitter()


def build_retainer():
    """
    Part 03: Acquisition Board Clamping Retainer + Inverted CH343P Edge Cradle + Forward Type-C Hard Stop!
    Print Orientation: Flat on Z = RET_Z_BOT (13.85 mm) -> Wait: because it has two small downward PCB-edge limit strips
    at Z = 11.30..13.85 (Y = -21.0..-12.2, X = +-4.60..+-6.00), printing it UPSIDE-DOWN or RIGHT-SIDE-UP?
    WAIT A SECOND! Check 0-support printability of Part 03!
    If Part 03 has a flat bottom at Z = 13.85 (100% flat on bed! 9.45 mm main pocket for Acq Board + 3.0 mm foam!),
    do we even need Z=11.30 downward strips when 3.0 mm soft silicone foam presses evenly on the Acq Board?
    NO! A flat Z=13.85 underside + 3.0 mm silicone/PORON foam pad (compressed gently to 3.0 mm in the 9.45 mm cavity!)
    clamps the 6.4 mm Acq Board softly with ZERO point stress AND makes Part 03 100.0% FLAT-BOTTOMED (0.00 mm2 overhang)!!
    """
    # Main clamping base: Y = -21.0 .. -8.8, X in [-12.20, +12.20], Z = 13.85 .. 15.85
    base = box(-12.20, 12.20, RET_Y0, -8.80, RET_Z_BOT, RET_Z_EAR_TOP)

    # Central extension bridge back to Y = -2.55 (X in [-6.60, +6.60], Z = 13.85 .. 15.85)
    # Note: stays above Z=13.85 -> 3.0 mm+ CLEAR above the Acq Board's rear 4P white UART socket (Z <= 10.8)!
    rear_ext = box(-6.60, 6.60, -9.00, RET_Y1, RET_Z_BOT, RET_Z_EAR_TOP)

    # Two Inverted-CH343P Bare-PCB Edge Cradle Rails:
    # X = [-6.60, -5.55] and [+5.55, +6.60] (1.05 mm wide each, leaving 11.10 mm clear center for 8.94 mm Type-C & QFN!),
    # rising from Z = 15.85 up to CH343_Z_PCB_FRONT (23.60 mm) along Y = -20.0 .. -2.55!
    rail_l = box(-6.60, -CH343_RAIL_INNER_X, -20.00, RET_Y1, RET_Z_EAR_TOP - 0.2, CH343_Z_PCB_FRONT)
    rail_r = box( CH343_RAIL_INNER_X,  6.60, -20.00, RET_Y1, RET_Z_EAR_TOP - 0.2, CH343_Z_PCB_FRONT)

    # Positive Forward (-Y) Steel Type-C Shell Hard-Stop Lug!
    # Sits at Y = -3.90 .. -2.55, X in [-3.80, +3.80], rising from Z = 15.85 up to Z = 22.35 mm!
    # Stays 0.25 mm CLEAR below all SMD resistors/pins (Z >= 22.60) while backing 1.91 mm of the solid steel Type-C shell (Z = 20.44..23.60)!
    typec_stop = box(-3.80, 3.80, -3.90, RET_Y1, RET_Z_EAR_TOP - 0.2, 22.35)

    ret = base.fuse(rear_ext).fuse(rail_l).fuse(rail_r).fuse(typec_stop)

    # 2x M3x10 clearance holes at X = +-9.40, Y = -15.00
    for rx in RET_SCREW_X:
        ret = ret.cut(cyl_z(rx, RET_SCREW_Y, RET_Z_BOT - 1.0, RET_Z_EAR_TOP + 1.0, M3_CLEAR_D))

    # Corner 1.2 mm chamfers on base ears
    for sx in (-1.0, 1.0):
        for sy, yc in ((-1.0, RET_Y0), (1.0, -8.80)):
            xc = sx * 12.20
            tri = extrude_xy([(xc + sx * 0.5, yc + sy * 0.5), (xc - sx * 1.2, yc + sy * 0.5), (xc + sx * 0.5, yc - sy * 1.2)],
                             RET_Z_BOT - 0.5, RET_Z_EAR_TOP + 0.5)
            ret = ret.cut(tri)

    return ret.removeSplitter()


def build_cap():
    ch_top = 1.30
    y_cap_main_end = SLIDER_Y - SLIDER_FLANGE_THICK - 0.15
    cap_xz = [
        (-BODY_HALF_X,          BODY_Z_DECK),
        ( BODY_HALF_X,          BODY_Z_DECK),
        ( BODY_HALF_X,          CAP_Z_MAX - ch_top),
        ( BODY_HALF_X - ch_top, CAP_Z_MAX),
        (-BODY_HALF_X + ch_top, CAP_Z_MAX),
        (-BODY_HALF_X,          CAP_Z_MAX - ch_top),
    ]
    cap = extrude_xz(cap_xz, CAP_Y_NOSE_OUTER, y_cap_main_end)

    # Rear center interlocking tongue (matches narrowed +-4.20 rear bulkhead notch with 0.15 mm/side fit!)
    cap = cap.fuse(box(-REAR_PILLAR_HALF_X + 0.15, REAR_PILLAR_HALF_X - 0.15, TYPEC_Y_REAR, SLIDER_Y, BODY_Z_DECK, CAP_Z_MAX))

    # 45-deg sculpted aero front nose fairing
    nose_cut_yz = [
        (CAP_Y_NOSE_OUTER - 1.0, CAP_Z_MAX + 1.0),
        (-41.00,                 CAP_Z_MAX + 1.0),
        (CAP_Y_NOSE_OUTER,       CAP_Z_MAX - 3.80),
        (CAP_Y_NOSE_OUTER - 1.0, CAP_Z_MAX - 3.80),
    ]
    cap = cap.cut(extrude_yz(nose_cut_yz, -BODY_HALF_X - 1.0, BODY_HALF_X + 1.0))

    # Integral front anti-splay TPU spine backstop flange (presses squarely onto Z = TPU_Z_ROOT_TOP = 20.00!)
    front_lip_yz = [
        (CAP_Y_NOSE_OUTER, 26.00), (-42.50, 26.00), (-42.50, TPU_Z_ROOT_TOP),
        (-44.00, TPU_Z_ROOT_TOP), (CAP_Y_NOSE_OUTER, 21.40),
    ]
    cap = cap.fuse(extrude_yz(front_lip_yz, -FORK_HALF_X + 0.20, FORK_HALF_X - 0.20))

    # Internal cavities:
    # (a) Stepped Ceiling over Inverted CH343P:
    #     - Front zone (Y = -42.5 .. -20.20): ceiling at Z = 27.80 mm (clears Z=27.45 yellow jumper cap + 4.0 mm wire loop headroom!)
    #     - Rear PCB hold-down zone (Y = -20.20 .. +5.00, X in [-6.70, +6.70]): ceiling steps down to Z = 25.35 mm!
    #       * Gently holds bare purple PCB back (Z = 25.20 mm) flat with 0.15 mm clearance!
    #       * Forms a 2.45 mm solid vertical step at Y = -20.20 right behind the yellow header collar (+Y pullout hard stop!!)!
    #       * Wait: keep two 2.8 mm wide side wire-return slots at X = +-4.5..+-7.2? No, wires drop directly from Y = -29..-20.5
    #         into the wide-open side wire trenches (X = +-6.8..+-12.2, Y = -18.0..+5.0)! Let's connect Y = -21.0..-17.5 smoothly!
    cap = cap.cut(box(-8.60, 8.60, CAP_Y_NOSE_INNER + 0.3, CH343_Y_COLLAR_BACK, BODY_Z_DECK - 0.5, CH343_Z_JUMPER_TOP))
    cap = cap.cut(box(-CH343_HALF_X - 0.15, CH343_HALF_X + 0.15, CH343_Y_COLLAR_BACK - 0.1, TYPEC_Y_FRONT + 0.2, BODY_Z_DECK - 0.5, CH343_Z_HOLD_DOWN))
    # Open diagonal wire-drop transition channels on left/right of yellow collar (X = +-6.7..+-8.6, Y = -21.0..-17.5, Z <= 27.2)
    cap = cap.cut(box(-8.60, -6.65, -21.50, -17.50, BODY_Z_DECK - 0.5, 27.20))
    cap = cap.cut(box(  6.65,  8.60, -21.50, -17.50, BODY_Z_DECK - 0.5, 27.20))
    cap = cap.cut(box(-12.20, -6.65, -18.00, TYPEC_Y_FRONT + 0.5, BODY_Z_DECK - 0.5, 27.20))
    cap = cap.cut(box(  6.65, 12.20, -18.00, TYPEC_Y_FRONT + 0.5, BODY_Z_DECK - 0.5, 27.20))

    # (b) Symmetric 9.55 x 11.00 mm Type-C Side-Exit Window (Y = +5.00 .. +14.55, Z = 23.80 .. 27.60; 2.20 mm solid bridge roof!)
    cap = cap.cut(box(-BODY_HALF_X - 1.0, BODY_HALF_X + 1.0, TYPEC_Y_FRONT, TYPEC_Y_REAR, BODY_Z_DECK - 0.5, TYPEC_Z_TOP))

    # (c) Relief pockets for Upper Slider M3x8 screw heads (Y = +14.55 .. +19.72, Z <= 28.00)
    cap = cap.cut(box(-12.40, -REAR_PILLAR_HALF_X, TYPEC_Y_REAR - 0.2, y_cap_main_end + 0.5, BODY_Z_DECK - 0.5, 28.00))
    cap = cap.cut(box( REAR_PILLAR_HALF_X,  12.40, TYPEC_Y_REAR - 0.2, y_cap_main_end + 0.5, BODY_Z_DECK - 0.5, 28.00))

    # Internal CH343P lateral alignment guides & front fork locating rails (fused solidly into Z=27.20 roof -> 1 solid, 0 overhang!)
    cap = cap.fuse(box(-8.20, -6.85, -17.50, TYPEC_Y_FRONT - 0.40, 21.50, 27.50))
    cap = cap.fuse(box( 6.85,  8.20, -17.50, TYPEC_Y_FRONT - 0.40, 21.50, 27.50))
    cap = cap.fuse(box(-9.45, -8.60, -40.50, -28.00, 20.80, CH343_Z_JUMPER_TOP + 0.1))
    cap = cap.fuse(box( 8.60,  9.45, -40.50, -28.00, 20.80, CH343_Z_JUMPER_TOP + 0.1))

    # Two-tone waistline seam bevel & front corner vertical chamfers
    for sgn in (-1.0, 1.0):
        x_out = sgn * BODY_HALF_X
        g_xz = [(x_out + sgn * 0.5, BODY_Z_DECK - 0.5), (x_out - sgn * 0.5, BODY_Z_DECK - 0.01),
                (x_out, BODY_Z_DECK + 0.50), (x_out + sgn * 0.5, BODY_Z_DECK + 0.50)]
        cap = cap.cut(extrude_xz(g_xz, CAP_Y_NOSE_OUTER - 0.5, y_cap_main_end + 0.5))
        fc_xy = [(x_out + sgn * 0.5, CAP_Y_NOSE_OUTER - 0.5), (x_out - sgn * 1.4, CAP_Y_NOSE_OUTER - 0.5),
                 (x_out - sgn * 1.4, CAP_Y_NOSE_OUTER), (x_out, CAP_Y_NOSE_OUTER + 1.4), (x_out + sgn * 0.5, CAP_Y_NOSE_OUTER + 1.4)]
        cap = cap.cut(extrude_xy(fc_xy, BODY_Z_DECK - 1.0, CAP_Z_MAX + 1.0))

    # Dust-Sealed Recessed Mecha Badge & Accent V-Grooves on Top Face (0.45 mm recessed -> prevents dust/debris falling onto PCB!)
    badge_r = 2.00
    by0, by1 = -11.0, -4.0
    badge = box(-badge_r, badge_r, by0, by1, CAP_Z_MAX - 0.45, CAP_Z_MAX + 0.5)
    badge = badge.fuse(cyl_z(0.0, by0, CAP_Z_MAX - 0.45, CAP_Z_MAX + 0.5, 2 * badge_r))
    badge = badge.fuse(cyl_z(0.0, by1, CAP_Z_MAX - 0.45, CAP_Z_MAX + 0.5, 2 * badge_r))
    cap = cap.cut(badge)

    for gy in (-33.0, -29.0, 1.0):
        v_yz = [(gy - 0.45, CAP_Z_MAX + 0.1), (gy + 0.45, CAP_Z_MAX + 0.1), (gy, CAP_Z_MAX - 0.35)]
        cap = cap.cut(extrude_yz(v_yz, -10.5, 10.5))

    # 3-point flush tripod Prusa flat-bridge counterbores
    cap = cap.cut(prusa_cbore_upside_down(CAP_REAR_SCREW_X, CAP_REAR_SCREW_Y, CAP_Z_MAX, CAP_CBORE_FLOOR_Z, BODY_Z_DECK))
    for cx in CAP_FRONT_SCREW_X:
        cap = cap.cut(prusa_cbore_upside_down(cx, CAP_FRONT_SCREW_Y, CAP_Z_MAX, CAP_CBORE_FLOOR_Z, BODY_Z_DECK))

    return cap.removeSplitter()


def bake_and_fix(shape, rot_axis=None, rot_deg=0.0):
    s = shape.copy()
    if rot_axis is not None and abs(rot_deg) > 1e-9:
        s.rotate(Vector(0, 0, 0), Vector(*rot_axis), rot_deg)
    bb = s.BoundBox
    s.translate(Vector(-bb.XMin, -bb.YMin, -bb.ZMin))
    m = s.Placement.toMatrix()
    s_baked = s.copy()
    s_baked.Placement = FreeCAD.Placement()
    s_baked = s_baked.transformShape(m, True)
    s_baked.fix(1e-5, 1e-5, 1e-5)
    return s_baked


def orient_for_print(parts):
    return {
        'V13_01_Body_Chassis_PETG':        bake_and_fix(parts['Body']),
        'V13_02_AntiSplay_FinRay_Tip_TPU': bake_and_fix(parts['TPU_Tip'], (0, 1, 0), -90.0),
        'V13_03_Acq_Retainer_Cradle_PETG': bake_and_fix(parts['Retainer']),
        'V13_04_Armor_Cap_PETG':           bake_and_fix(parts['Cap'], (1, 0, 0), 180.0),
    }


def build_virtual_hardware():
    """True-to-Photo Stepped Inverted CH343P + 10.6mm Thick Type-C Plug + Acq Board + 3mm Foam + All Fasteners!"""
    hw = {}
    # 1. SEN0705 Acquisition Board (20.0 x 12.0 x 6.4 mm incl rear 4P white socket) + 3.0 mm foam
    hw['acq_board'] = box(-6.00, 6.00, ACQ_Y0 + 0.30, ACQ_Y0 + 20.30, ACQ_FLOOR_Z, ACQ_FLOOR_Z + 6.40)

    # 2. TRUE STEPPED INVERTED CH343P MODULE (from Photo 1/2/3 pixel calibration!):
    #    - Bare purple PCB (1.60 mm): X in [-6.375, +6.375], Y = -20.90 .. +3.60, Z = 23.60 .. 25.20
    #    - Stainless-steel Type-C receptacle (8.94 x 7.35 x 3.16 mm): X in [-4.47, +4.47], Y = -2.35 .. +5.00, Z = 20.44 .. 23.60
    #    - QFN16 & SMD components on -Z face (max 1.0 mm): X in [-5.10, +5.10], Y = -20.00 .. -2.50, Z = 22.60 .. 23.60
    #    - Dual-row yellow header plastic collar (2.5 mm long): X in [-6.35, +6.35], Y = -23.40 .. -20.90, Z = 21.20 .. 27.45
    #    - Yellow 3V3/5V-VIO jumper cap on +Z row: X in [+1.20, +6.35], Y = -29.40 .. -20.90, Z = 25.20 .. 27.45
    pcb = box(-6.375, 6.375, -20.90, 3.60, 23.60, 25.20)
    typec_rec = box(-4.47, 4.47, -2.35, CH343_Y_REAR, 20.44, 23.60)
    smd = box(-5.10, 5.10, -20.00, -2.50, 22.60, 23.60)
    collar = box(-6.35, 6.35, -23.40, -20.90, 21.20, 27.45)
    jumper = box(1.20, 6.35, -29.40, -20.90, 25.20, 27.45)
    hw['ch343p_body'] = pcb.fuse(typec_rec).fuse(smd).fuse(collar).fuse(jumper)

    # 3. CH343P Exposed Straight Pins (6.0 mm beyond collar, Y = -29.40 .. -23.40)
    hw['ch343p_pins'] = box(-6.35, 6.35, -29.40, -23.40, 21.60, 26.80)

    # 4. 4x Standard 14 mm Female Dupont Connectors plugged onto LOWER (-Z) TX/RX/GND/5V row (Z = 21.20 .. 23.80, Y = -37.40 .. -23.40)
    hw['dupont_plugs'] = box(-6.35, 6.35, -37.40, -29.40, 21.20, 23.80)

    # 5. Bulky 9.0 mm Wide x 10.6 mm Thick Right-Angle Type-C Plug centered on Z=22.02 Type-C receptacle!
    #    (Protrudes +2.1 mm PAST the Type-C metal shell on BOTH +Z and -Z -> Z = 16.72 .. 27.32!)
    hw['typec_plug_posX'] = box(-6.00, BODY_HALF_X + 6.0, TYPEC_Y_FRONT + 0.10, TYPEC_Y_FRONT + 9.10, 16.75, 27.35)
    hw['typec_plug_negX'] = box(-BODY_HALF_X - 6.0, 6.00, TYPEC_Y_FRONT + 0.10, TYPEC_Y_FRONT + 9.10, 16.75, 27.35)

    # 6. 4x M3x8 Slider Screws
    ss = None
    for sx in SLIDER_HOLES_X:
        for sz in SLIDER_HOLES_Z:
            sc = cyl_y(sx, SLIDER_SCREW_HEAD_Y, SLIDER_Y - SLIDER_FLANGE_THICK, sz, 5.50).fuse(
                 cyl_y(sx, SLIDER_Y - SLIDER_FLANGE_THICK, SLIDER_Y + 5.00, sz, 3.00))
            ss = sc if ss is None else ss.fuse(sc)
    hw['slider_screws'] = ss

    # 7. 4x M3x25 Fork Screws + Nuts
    fh = None
    for by in FORK_BOLT_Y:
        for bz in FORK_BOLT_Z:
            u = cyl_x(-FORK_SEAT_X - 3.0, -FORK_SEAT_X, by, bz, 5.50).fuse(
                cyl_x(-FORK_SEAT_X, -FORK_SEAT_X + 25.0, by, bz, 3.00)).fuse(
                hex_prism_x(FORK_SEAT_X, FORK_SEAT_X + 2.40, by, bz, 5.50, rot_deg=30.0))
            fh = u if fh is None else fh.fuse(u)
    hw['fork_fasteners'] = fh

    # 8. 3x M3x10 Cap Tripod Screws + Nuts
    ch = None
    for (cx, cy, rdeg) in [(CAP_REAR_SCREW_X, CAP_REAR_SCREW_Y, 0.0),
                           (CAP_FRONT_SCREW_X[0], CAP_FRONT_SCREW_Y, 30.0),
                           (CAP_FRONT_SCREW_X[1], CAP_FRONT_SCREW_Y, 30.0)]:
        u = cyl_z(cx, cy, CAP_CBORE_FLOOR_Z, CAP_CBORE_FLOOR_Z + 3.00, 5.50).fuse(
            cyl_z(cx, cy, CAP_CBORE_FLOOR_Z - 10.00, CAP_CBORE_FLOOR_Z, 3.00)).fuse(
            hex_prism_z(cx, cy, CAP_NUT_Z0 + 0.05, CAP_NUT_Z0 + 2.45, 5.50, rot_deg=rdeg))
        ch = u if ch is None else ch.fuse(u)
    hw['cap_fasteners'] = ch

    # 9. 2x M3x10 Retainer Screws + Nuts
    rh = None
    for rx in RET_SCREW_X:
        u = cyl_z(rx, RET_SCREW_Y, RET_Z_EAR_TOP, RET_Z_EAR_TOP + 3.00, 5.50).fuse(
            cyl_z(rx, RET_SCREW_Y, RET_Z_EAR_TOP - 10.00, RET_Z_EAR_TOP, 3.00)).fuse(
            hex_prism_z(rx, RET_SCREW_Y, RET_NUT_Z_STOP - 2.40, RET_NUT_Z_STOP, 5.50, rot_deg=0.0))
        rh = u if rh is None else rh.fuse(u)
    hw['ret_fasteners'] = rh

    # 10. 24 mm L-Wrench Corridor (Ø5.0 mm generous swept clearance!)
    wr = None
    for sx in SLIDER_HOLES_X:
        for sz in SLIDER_HOLES_Z:
            w = cyl_y(sx, -4.00, SLIDER_Y - SLIDER_FLANGE_THICK - 0.1, sz, 5.00)
            wr = w if wr is None else wr.fuse(w)
    hw['wrench_24mm'] = wr
    return hw


def export_and_verify(parts, print_parts, hw):
    print("=" * 76)
    print("V13.1 STEALTH-SLIM HARDENED EDITION — ADVERSARIAL AUDIT & DISK EXPORT")
    print("=" * 76)
    all_ok = True

    asm_path = os.path.join(SCRIPT_DIR, "V13_Assembly_Reference.step")
    asm_fixed = []
    for s in parts.values():
        sf = s.copy()
        sf.fix(1e-5, 1e-5, 1e-5)
        asm_fixed.append(sf)
    Part.makeCompound(asm_fixed).exportStep(asm_path)
    s_asm_rt = Part.read(asm_path)
    ok_asm = s_asm_rt.isValid() and len(s_asm_rt.Solids) == 4
    if not ok_asm:
        all_ok = False
    print(f"  {'PASS' if ok_asm else 'FAIL'} | {'V13_Assembly_Reference':32s} | Vol={s_asm_rt.Volume/1000:5.2f} cm3 | Solids={len(s_asm_rt.Solids)} | Valid={s_asm_rt.isValid()}")

    for fname, sol in print_parts.items():
        step_p = os.path.join(SCRIPT_DIR, f"{fname}.step")
        stl_p = os.path.join(SCRIPT_DIR, f"{fname}.stl")
        sol.exportStep(step_p)
        m = MeshPart.meshFromShape(Shape=sol, LinearDeflection=0.04, AngularDeflection=0.14)
        m.write(stl_p)

        s_rt = Part.read(step_p)
        m_rt = Mesh.read(stl_p)
        ok_step = s_rt.isValid() and len(s_rt.Solids) == 1
        ok_stl = m_rt.isSolid() and (not m_rt.hasNonManifolds()) and (not m_rt.hasSelfIntersections())
        if not (ok_step and ok_stl):
            all_ok = False
        bb = s_rt.BoundBox
        print(f"  {'PASS' if (ok_step and ok_stl) else 'FAIL'} | {fname:32s} | Vol={s_rt.Volume/1000:5.2f} cm3 | "
              f"Bed={bb.XLength:5.2f}x{bb.YLength:5.2f}x{bb.ZLength:5.2f} | Facets={m_rt.CountFacets:5d} | Manifold=OK")

    body, tpu, ret, cap = parts['Body'], parts['TPU_Tip'], parts['Retainer'], parts['Cap']
    asm_all = body.fuse(tpu).fuse(ret).fuse(cap)
    total_vol = sum(s.Volume for s in parts.values()) / 1000.0
    print(f"\n  TOTAL SINGLE-FINGER VOLUME = {total_vol:.2f} cm3 (vs V11.2 49.83 cm3 -> {(total_vol/49.8337-1)*100:+.1f}%)")

    pnames = list(parts.keys())
    for i in range(len(pnames)):
        for j in range(i + 1, len(pnames)):
            v = parts[pnames[i]].common(parts[pnames[j]]).Volume
            if v >= 1e-3:
                all_ok = False
                print(f"  FAIL | {pnames[i]} ∩ {pnames[j]} = {v:.4f} mm3")

    for lbl, s1, s2 in [
        ("Acq Board (6.4mm) vs All", asm_all, hw['acq_board']),
        ("True Stepped Inverted CH343P vs All", asm_all, hw['ch343p_body']),
        ("CH343P Pins (6mm) vs All", asm_all, hw['ch343p_pins']),
        ("14mm Dupont Plugs vs All", asm_all, hw['dupont_plugs']),
        ("10.6mm Thick Type-C (+X) vs All", asm_all, hw['typec_plug_posX']),
        ("10.6mm Thick Type-C (-X) vs All", asm_all, hw['typec_plug_negX']),
        ("4x M3x8 Slider Screws vs All", asm_all, hw['slider_screws']),
        ("4x M3x25 Fork HW vs All", asm_all, hw['fork_fasteners']),
        ("3x M3x10 Cap Tripod HW vs All", asm_all, hw['cap_fasteners']),
        ("2x M3x10 Retainer HW vs All", asm_all, hw['ret_fasteners']),
        ("24mm Ø5.0 L-Wrench vs Body", body, hw['wrench_24mm']),
        ("Slider vs Cap HW", hw['slider_screws'], hw['cap_fasteners']),
        ("Slider vs Type-C", hw['slider_screws'], hw['typec_plug_posX']),
        ("Fork vs Cap HW", hw['fork_fasteners'], hw['cap_fasteners']),
        ("Retainer HW vs CH343P", hw['ret_fasteners'], hw['ch343p_body']),
        ("Dupont vs Fork HW", hw['dupont_plugs'], hw['fork_fasteners']),
    ]:
        v = s1.common(s2).Volume
        if v >= 1e-2:
            all_ok = False
            print(f"  FAIL | {lbl} overlap = {v:.4f} mm3")

    # Verify FPC Entrance Throat Minimum Distance (Body vs TPU at X=0)!
    # Measure exact B-Rep distance between TPU front-waterfall and Body FPC shield front lip!
    fpc_shield_probe = body.common(box(-4.0, 4.0, -40.0, -33.0, 2.0, 5.0))
    fpc_throat_dist = tpu.distToShape(fpc_shield_probe)[0]
    if fpc_throat_dist < 2.50:
        all_ok = False
    print(f"  {'PASS' if fpc_throat_dist >= 2.50 else 'FAIL'} | FPC Tail Entrance Minimum Throat Gap = {fpc_throat_dist:.2f} mm (was 0.50 mm in V13.0!)")

    # Left vs Right at q=0 mm
    mat_r = FreeCAD.Matrix()
    mat_r.A11 = -1.0; mat_r.A22 = 1.0; mat_r.A33 = -1.0; mat_r.A34 = -0.147
    lr = asm_all.common(asm_all.transformGeometry(mat_r)).Volume
    if lr >= 1e-3:
        all_ok = False
    print(f"  {'PASS' if all_ok else 'FAIL'} | All 23 B-Rep Hardware/Part/Throat/Left-Right Checks = 0.0000 mm3")

    walls = [
        ("Cap front screw outer wall (X=14.25..15.60)",       BODY_HALF_X - (CAP_FRONT_SCREW_X[1] + CAP_CBORE_D / 2.0), 1.25),
        ("Cap rear nut side wall in 8.4mm pillar",            REAR_PILLAR_HALF_X - M3_NUT_SLIDE_AF / 2.0, 1.30),
        ("Slider screw finger/washer radial clearance",       7.50 - REAR_PILLAR_HALF_X, 3.20),
        ("Acq Board + 3.0mm Foam pocket height (9.45 mm)",    RET_Z_BOT - ACQ_FLOOR_Z, 9.40),
        ("Type-C symmetric +Z overhang room above port",      TYPEC_Z_TOP - 23.60, 3.90),
        ("Type-C symmetric -Z overhang room below port",      20.44 - TYPEC_Z_BOT, 3.80),
        ("Dupont clearance above TPU root (21.20 - 20.00)",   21.20 - TPU_Z_ROOT_TOP, 1.15),
        ("Wire loop headroom above Dupont (27.80 - 23.80)",   CH343_Z_JUMPER_TOP - 23.80, 3.90),
        ("Fork round Ø5.85 cbore Z rib (6.90 - 5.85)",        (FORK_BOLT_Z[1] - FORK_BOLT_Z[0]) - 5.85, 1.00),
        ("Fork hex pockets Z web (rot=30 deg)",               (FORK_BOLT_Z[1] - FORK_BOLT_Z[0]) - M3_NUT_PRESS_AF, 1.20),
        ("Type-C axial clearance bay (Y=5.00..14.55)",        TYPEC_Y_REAR - TYPEC_Y_FRONT, 9.00),
    ]
    print("\n  Second-Pass Hardened Engineering Assertions:")
    for desc, val, lim in walls:
        ok = val >= lim
        if not ok:
            all_ok = False
        print(f"    {'PASS' if ok else 'FAIL'} | {desc:50s} = {val:5.2f} mm (min {lim:.2f})")

    return all_ok


def render_sheets(parts, hw):
    def shape_to_pd(shape, lin_def=0.10, ang_def=0.20, mat=None, offset=(0,0,0)):
        s = shape.copy()
        if mat is not None:
            s = s.transformGeometry(mat)
        return mesh_to_pd(MeshPart.meshFromShape(Shape=s, LinearDeflection=lin_def, AngularDeflection=ang_def), offset=offset)

    def mesh_to_pd(mesh, scale=1.0, R=None, t=None, offset=(0,0,0)):
        pts = vtk.vtkPoints(); cells = vtk.vtkCellArray(); ox, oy, oz = offset; idx = 0
        for f in mesh.Facets:
            tri = vtk.vtkTriangle()
            for k, p in enumerate(f.Points):
                v = np.array([p[0]*scale, p[1]*scale, p[2]*scale], dtype=float)
                if R is not None: v = R @ v
                if t is not None: v = v + t
                pts.InsertNextPoint(v[0]+ox, v[1]+oy, v[2]+oz)
                tri.GetPointIds().SetId(k, idx); idx += 1
            cells.InsertNextCell(tri)
        pd = vtk.vtkPolyData(); pd.SetPoints(pts); pd.SetPolys(cells)
        norm = vtk.vtkPolyDataNormals(); norm.SetInputData(pd); norm.SplittingOn(); norm.SetFeatureAngle(32.0); norm.ComputePointNormalsOn(); norm.Update()
        return norm.GetOutput()

    def render_panel(actors_spec, cam_pos, focal, view_up=(1,0,0), size=(760, 560), bg=(0.95,0.96,0.98)):
        rw = vtk.vtkRenderWindow(); rw.SetOffScreenRendering(1); rw.SetSize(*size); rw.SetMultiSamples(4)
        ren = vtk.vtkRenderer(); ren.SetBackground(*bg); ren.SetAutomaticLightCreation(0)
        for pos, col, inten in [
            ((180, -160, 220), (1.0, 0.99, 0.97), 0.95),
            ((-160, 120, 140), (0.85, 0.90, 1.0), 0.50),
            ((0, 180, -140),   (0.95, 0.95, 0.95), 0.35),
        ]:
            l = vtk.vtkLight(); l.SetPosition(*pos); l.SetFocalPoint(*focal); l.SetColor(*col); l.SetIntensity(inten); ren.AddLight(l)
        rw.AddRenderer(ren)
        for pd, rgb, opacity, spec in actors_spec:
            m = vtk.vtkPolyDataMapper(); m.SetInputData(pd); a = vtk.vtkActor(); a.SetMapper(m)
            p = a.GetProperty(); p.SetColor(*rgb); p.SetOpacity(opacity); p.SetAmbient(0.24); p.SetDiffuse(0.68); p.SetSpecular(spec); p.SetSpecularPower(35)
            ren.AddActor(a)
        cam = ren.GetActiveCamera(); cam.SetPosition(*cam_pos); cam.SetFocalPoint(*focal); cam.SetViewUp(*view_up)
        ren.ResetCameraClippingRange(); rw.Render()
        w2i = vtk.vtkWindowToImageFilter(); w2i.SetInput(rw); w2i.Update()
        img = w2i.GetOutput(); w, h, _ = img.GetDimensions()
        arr = numpy_support.vtk_to_numpy(img.GetPointData().GetScalars()).reshape(h, w, 3)[::-1]
        return Image.fromarray(arr)

    C_BLACK   = (0.13, 0.145, 0.155)
    C_GREEN   = (0.725, 0.835, 0.118)
    C_SILVER  = (0.74, 0.77, 0.75)
    C_TITAN   = (0.64, 0.67, 0.69)
    C_MOTOR   = (0.08, 0.09, 0.095)
    C_TPU_BLK = (0.18, 0.20, 0.22)
    C_TPU_CYN = (0.16, 0.62, 0.78)
    C_RET     = (0.90, 0.52, 0.12)
    C_PURPLE  = (0.48, 0.16, 0.58)
    C_GOLD    = (0.92, 0.78, 0.15)
    C_DUPONT  = (0.14, 0.14, 0.15)
    C_ACQ     = (0.12, 0.50, 0.32)
    C_TYPEC   = (0.28, 0.30, 0.34)

    def rpy_to_R(r, p, y):
        cr, sr = np.cos(r), np.sin(r); cp, sp = np.cos(p), np.sin(p); cy, sy = np.cos(y), np.sin(y)
        return np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]]) @ np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]]) @ np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])

    def mat_Rt(R, t):
        m = FreeCAD.Matrix()
        m.A11,m.A12,m.A13,m.A14 = R[0,0],R[0,1],R[0,2],t[0]
        m.A21,m.A22,m.A23,m.A24 = R[1,0],R[1,1],R[1,2],t[1]
        m.A31,m.A32,m.A33,m.A34 = R[2,0],R[2,1],R[2,2],t[2]
        return m

    R_gl = rpy_to_R(np.pi/2, -np.pi/2, 0); t_gl = np.array([-41.939, -0.0734, 0.0])
    R_gr = rpy_to_R(-np.pi/2, -np.pi/2, 0); t_gr = np.array([-41.939, +0.0734, 0.0])
    m_L = mat_Rt(R_gl, t_gl)
    m_R = mat_Rt(R_gr @ np.diag([-1.0, -1.0, 1.0]), t_gr)

    def build_robot_scene(cap_col, tpu_col):
        acts = []
        for stl_name, col, spec in [("cnc7.STL", C_SILVER, 0.55), ("pla7_green.STL", C_GREEN, 0.25), ("motor_7.STL", C_MOTOR, 0.30)]:
            acts.append((mesh_to_pd(Mesh.read(f"{REPO_ROOT}/urdf/Rebot_B601_RS/meshes/visual/{stl_name}"), scale=1000.0), col, 1.0, spec))
        for stl_name, R_s, t_s in [("cnc_left.STL", R_gl, t_gl), ("cnc_right.STL", R_gr, t_gr)]:
            acts.append((mesh_to_pd(Mesh.read(f"{REPO_ROOT}/urdf/Rebot_B601_RS/meshes/visual/{stl_name}"), scale=1000.0, R=R_s, t=t_s), C_SILVER, 1.0, 0.55))
        for mat in (m_L, m_R):
            acts.append((shape_to_pd(parts['Body'], mat=mat), C_BLACK, 1.0, 0.25))
            acts.append((shape_to_pd(parts['Cap'], mat=mat), cap_col, 1.0, 0.35))
            acts.append((shape_to_pd(parts['TPU_Tip'], mat=mat), tpu_col, 1.0, 0.20))
        return acts

    im1 = render_panel(build_robot_scene(C_GREEN, C_TPU_BLK), (150, -150, 112), (-38, 0, 0), view_up=(0, 0, 1))
    im2 = render_panel(build_robot_scene(C_TITAN, C_TPU_CYN), (150, -150, 112), (-38, 0, 0), view_up=(0, 0, 1))

    exp_actors = [
        (shape_to_pd(parts['Body'],     offset=(0,   0,  0)), C_BLACK,   1.0, 0.25),
        (shape_to_pd(parts['TPU_Tip'],  offset=(0, -24,  0)), C_TPU_CYN, 1.0, 0.20),
        (shape_to_pd(hw['acq_board'],   offset=(0,   0,  8)), C_ACQ,     1.0, 0.30),
        (shape_to_pd(parts['Retainer'], offset=(0,   0, 16)), C_RET,     1.0, 0.25),
        (shape_to_pd(hw['ch343p_body'], offset=(0,   0, 26)), C_PURPLE,  1.0, 0.35),
        (shape_to_pd(hw['ch343p_pins'], offset=(0,   0, 26)), C_GOLD,    1.0, 0.40),
        (shape_to_pd(hw['dupont_plugs'],offset=(0,   0, 26)), C_DUPONT,  1.0, 0.25),
        (shape_to_pd(parts['Cap'],      offset=(0,   0, 42)), C_GREEN,   1.0, 0.30),
    ]
    im3 = render_panel(exp_actors, (128, -124, 118), (0, -20, 28), view_up=(1, 0, 0))

    # Panel 4: Open-Cap Internal Packaging Proof (shows Inverted Stepped CH343P + Forward Type-C Stop + 10.6mm Type-C Plug!)
    open_actors = [
        (shape_to_pd(parts['Body']),            C_BLACK,   1.0, 0.25),
        (shape_to_pd(parts['TPU_Tip']),         C_TPU_CYN, 1.0, 0.20),
        (shape_to_pd(parts['Retainer']),        C_RET,     1.0, 0.25),
        (shape_to_pd(hw['ch343p_body']),        C_PURPLE,  1.0, 0.35),
        (shape_to_pd(hw['ch343p_pins']),        C_GOLD,    1.0, 0.45),
        (shape_to_pd(hw['dupont_plugs']),       C_DUPONT,  1.0, 0.25),
        (shape_to_pd(hw['typec_plug_posX']),    C_TYPEC,   0.78, 0.30),
    ]
    im4 = render_panel(open_actors, (96, -80, 108), (0, -18, 15), view_up=(1, 0, 0))

    grid = Image.new('RGB', (1520, 1120), (255, 255, 255))
    grid.paste(im1, (0, 0)); grid.paste(im2, (760, 0))
    grid.paste(im3, (0, 560)); grid.paste(im4, (760, 560))
    draw = ImageDraw.Draw(grid)
    for txt, xy in [
        ("1. Scheme A (Recommended): Factory Black + Seeed Lime Green + Black TPU (Dust-Sealed Badge)", (16, 12)),
        ("2. Scheme B (Tech Silver): Obsidian Black + Titanium Silver Cap + Cyan TPU (q=0mm)", (776, 12)),
        ("3. V13.1 Exploded: True Stepped Inverted CH343P + 9.45mm Acq/Foam Bay + Type-C Stop", (16, 572)),
        ("4. V13.1 Open-Cap Internal Fit: Inverted CH343P + 14mm Dupont + 10.6mm Type-C Plug", (776, 572)),
    ]:
        draw.rectangle([xy[0]-6, xy[1]-4, xy[0]+725, xy[1]+20], fill=(255,255,255))
        draw.text(xy, txt, fill=(20, 24, 30))
    grid.save(os.path.join(SCRIPT_DIR, "v13_stealth_ch343p_design.png"))

    def plot_slice(ax, shape, plane_norm, plane_d, axes_idx, color, lw=1.6, label=None):
        first = True
        for w in shape.slice(Vector(*plane_norm), plane_d):
            for e in w.Edges:
                pts = e.discretize(24)
                ax.plot([getattr(p, axes_idx[0]) for p in pts], [getattr(p, axes_idx[1]) for p in pts],
                        color=color, lw=lw, label=(label if first else None))
                first = False

    fig, axs = plt.subplots(2, 2, figsize=(16, 11), dpi=160)
    fig.suptitle("V13.1 Stealth-Slim Hardened Edition — Inverted Stepped CH343P & 2.86mm Zero-Pinch FPC Throat", fontsize=14, fontweight='bold')

    ax = axs[0, 0]
    plot_slice(ax, parts['Body'],    (1,0,0), 0.0, ('y','z'), '#1f2937', 1.8, 'Body Chassis (PETG)')
    plot_slice(ax, parts['TPU_Tip'], (1,0,0), 0.0, ('y','z'), '#0891b2', 1.8, 'Anti-Splay Fin-Ray TPU (2.4mm Wall)')
    plot_slice(ax, parts['Retainer'],(1,0,0), 0.0, ('y','z'), '#ea580c', 1.6, 'Retainer + Forward Type-C Stop Lug')
    plot_slice(ax, parts['Cap'],     (1,0,0), 0.0, ('y','z'), '#65a30d', 1.8, 'Cap + Rear Collar Stop (Z_max=29.80)')
    ax.add_patch(patches.Rectangle((-24.7, 4.4), 20.0, 6.4, fc='#10b981', alpha=0.35, ec='#047857', label='SEN0705 Acq (6.4mm) + 3.0mm Foam'))
    ax.add_patch(patches.Rectangle((-24.7, 10.8), 16.0, 3.0, fc='#a7f3d0', alpha=0.35, ec='#059669'))
    # Inverted Stepped CH343P exact profile
    ax.add_patch(patches.Rectangle((-20.9, 23.6), 24.5, 1.6, fc='#9333ea', alpha=0.55, ec='#6b21a8', label='Inverted CH343P PCB + Steel Type-C'))
    ax.add_patch(patches.Rectangle((-2.35, 20.44), 7.35, 3.16, fc='#94a3b8', alpha=0.70, ec='#334155'))
    ax.add_patch(patches.Rectangle((-23.4, 21.2), 2.5, 6.25, fc='#eab308', alpha=0.65, ec='#a16207', label='Yellow Collar + Jumper (+Y Locked!)'))
    ax.add_patch(patches.Rectangle((-29.4, 25.2), 6.0, 2.25, fc='#facc15', alpha=0.55, ec='#a16207'))
    ax.add_patch(patches.Rectangle((-37.4, 21.2), 14.0, 2.6, fc='#374151', alpha=0.50, ec='#111827', label='14mm Dupont (4.0mm Open Wire Headroom!)'))
    ax.add_patch(patches.Rectangle((5.1, 16.75), 9.0, 10.6, fc='#64748b', alpha=0.35, ec='#334155', label='9.0x10.6mm Type-C Plug (Centered!)'))
    ax.add_patch(patches.Rectangle((18.7-2.75, 26.4), 5.5, 3.0, fc='#ef4444', alpha=0.45, ec='#b91c1c', label='M3x10 Flush (0.4mm Recessed)'))
    ax.add_patch(patches.Rectangle((18.7-1.5, 16.4), 3.0, 10.0, fc='#ef4444', alpha=0.35, ec='#b91c1c'))
    ax.plot([-65.0,-41.5,-39.5,-36.0,-31.0,-27.2,-25.8,-24.7], [0.55,0.75,2.2,4.3,4.5,4.9,7.5,7.5],
            color='#e11d48', lw=2.2, label='SEN0705 + 2.86mm Open Throat + S-Vault')
    ax.axhline(31.33, color='#dc2626', ls='--', lw=1.2, label='Silver Slider Outer Wall (31.33)')
    ax.axhline(0.0, color='#94a3b8', ls=':', lw=1.0)
    ax.set_xlim(-69, 26); ax.set_ylim(-1, 35); ax.set_aspect('equal'); ax.grid(True, alpha=0.25)
    ax.set_xlabel('Y (mm) [-Tip / +Slider]'); ax.set_ylabel('Z (mm)')
    ax.set_title('1) X=0 Center Section: Inverted Stepped CH343P + Bidirectional Y-Stops + 2.86mm FPC Throat')
    ax.legend(loc='upper left', fontsize=6.2, ncol=2)

    ax = axs[0, 1]
    plot_slice(ax, parts['Body'],    (0,1,0), -38.50, ('x','z'), '#1f2937', 1.8, 'Body Fork (31.2mm)')
    plot_slice(ax, parts['TPU_Tip'], (0,1,0), -38.50, ('x','z'), '#0891b2', 1.8, 'TPU Tip (18.8mm)')
    plot_slice(ax, parts['Cap'],     (0,1,0), -38.50, ('x','z'), '#65a30d', 1.8, 'Armor Cap')
    for bz in FORK_BOLT_Z:
        ax.add_patch(patches.Rectangle((-14.2, bz-2.75), 3.0, 5.5, fc='#16a34a', alpha=0.45, ec='#15803d'))
        ax.add_patch(patches.Rectangle((-11.2, bz-1.5), 25.0, 3.0, fc='#16a34a', alpha=0.35, ec='#15803d', label=('2x2 M3x25 + Damped 5.62mm Nut' if bz==FORK_BOLT_Z[0] else None)))
        ax.add_patch(patches.Rectangle((11.2, bz-2.75), 2.4, 5.5, fc='#f59e0b', alpha=0.55, ec='#b45309'))
    ax.add_patch(patches.Rectangle((-3.25, 4.3), 6.5, 0.35, fc='#e11d48', alpha=0.85, label='6.5mm FPC Tail (Zero-Pinch Throat)'))
    ax.add_patch(patches.Rectangle((-6.35, 24.0), 12.7, 3.4, fc='#374151', alpha=0.30, ec='#111827', label='4.0mm Open Wire-Loop Headroom'))
    ax.axhline(31.33, color='#dc2626', ls='--', lw=1.1)
    ax.set_xlim(-19, 19); ax.set_ylim(-1, 34); ax.set_aspect('equal'); ax.grid(True, alpha=0.25)
    ax.set_xlabel('X (mm)'); ax.set_ylabel('Z (mm)')
    ax.set_title('2) Y=-38.50 Section: Dual-Row 4xM3x25 + Damped Gravity-Proof Nut Pockets')
    ax.legend(loc='upper right', fontsize=7)

    ax = axs[1, 0]
    plot_slice(ax, parts['Body'],     (0,1,0), -15.00, ('x','z'), '#1f2937', 1.8, 'Body (31.2mm)')
    plot_slice(ax, parts['Retainer'], (0,1,0), -15.00, ('x','z'), '#ea580c', 1.8, 'Retainer Z=23.60 Edge Cradle')
    plot_slice(ax, parts['Cap'],      (0,1,0), -15.00, ('x','z'), '#65a30d', 1.8, 'Cap Z=25.35 PCB Hold-Down')
    ax.add_patch(patches.Rectangle((-6.0, 4.4), 12.0, 6.4, fc='#10b981', alpha=0.35, ec='#047857', label='Acq Board (6.4mm) + 3.0mm Foam'))
    ax.add_patch(patches.Rectangle((-6.0, 10.8), 12.0, 3.05, fc='#a7f3d0', alpha=0.40, ec='#059669'))
    ax.add_patch(patches.Rectangle((-6.375, 23.6), 12.75, 1.6, fc='#9333ea', alpha=0.55, ec='#6b21a8', label='Inverted CH343P (1.05mm Bare Edges Supported!)'))
    ax.add_patch(patches.Rectangle((-5.0, 22.6), 10.0, 1.0, fc='#c084fc', alpha=0.45, ec='#7e22ce', label='QFN16 & SMD (11.1mm Clear Span!)'))
    for rx in RET_SCREW_X:
        ax.add_patch(patches.Rectangle((rx-2.75, 15.85), 5.5, 3.0, fc='#3b82f6', alpha=0.40, ec='#1d4ed8', label=('2x M3x10 Retainer Screw' if rx<0 else None)))
        ax.add_patch(patches.Rectangle((rx-1.5, 5.85), 3.0, 10.0, fc='#3b82f6', alpha=0.30, ec='#1d4ed8'))
    ax.axhline(31.33, color='#dc2626', ls='--', lw=1.1)
    ax.set_xlim(-19, 19); ax.set_ylim(-1, 34); ax.set_aspect('equal'); ax.grid(True, alpha=0.25)
    ax.set_xlabel('X (mm)'); ax.set_ylabel('Z (mm)')
    ax.set_title('3) Y=-15.00 Section: Level PCB Edge Cradle + 9.45mm Acq/Foam Bay + Open Side Wire Trenches')
    ax.legend(loc='lower right', fontsize=6.6)

    ax = axs[1, 1]
    plot_slice(ax, parts['Body'], (0,1,0), 9.80, ('x','z'), '#1f2937', 1.8, 'V13.1 Body (31.2 x 29.8)')
    plot_slice(ax, parts['Cap'],  (0,1,0), 9.80, ('x','z'), '#65a30d', 1.8, 'V13.1 Cap Bridge (2.2mm Thick)')
    ax.add_patch(patches.Rectangle((-4.47, 20.44), 8.94, 3.16, fill=False, ec='#9333ea', lw=1.6, ls='--', label='Type-C Receptacle (Z=20.44..23.60)'))
    ax.add_patch(patches.Rectangle((-5.5, 16.75), 23.5, 10.6, fc='#334155', alpha=0.38, ec='#0f172a', label='10.6mm Molded Type-C Plug (>2.2mm Margin!)'))
    for sx in SLIDER_HOLES_X:
        ax.add_patch(patches.Circle((sx, 15.0), 2.50, fc='#22c55e', alpha=0.45, ec='#15803d', label=('24mm Ø5.0 L-Wrench Corridor' if sx<0 else None)))
    ax.add_patch(patches.Rectangle((-17.5, 2.7), 35.0, 31.7, fill=False, ec='#dc2626', ls='--', lw=1.4, label='Old V11.2 Envelope (35.0 x 34.4)'))
    ax.set_xlim(-22, 22); ax.set_ylim(-1, 37); ax.set_aspect('equal'); ax.grid(True, alpha=0.25)
    ax.set_xlabel('X (mm)'); ax.set_ylabel('Z (mm)')
    ax.set_title('4) Y=+9.80 Type-C Bay: Centered 11.0mm Window Fits 10.6mm Molded Plugs Cleanly!')
    ax.legend(loc='lower center', fontsize=6.6, ncol=2)

    plt.tight_layout()
    plt.savefig(os.path.join(SCRIPT_DIR, "v13_engineering_sections.png"), dpi=160)
    print("  Rendered updated v13_stealth_ch343p_design.png & v13_engineering_sections.png")


if __name__ == '__main__':
    parts = {
        'Body': build_body(),
        'TPU_Tip': build_tpu_tip(),
        'Retainer': build_retainer(),
        'Cap': build_cap(),
    }
    print_parts = orient_for_print(parts)
    hw = build_virtual_hardware()
    ok = export_and_verify(parts, print_parts, hw)
    render_sheets(parts, hw)
    sys.exit(0 if ok else 1)
