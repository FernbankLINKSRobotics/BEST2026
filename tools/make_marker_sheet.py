#!/usr/bin/env python3
"""make_marker_sheet.py -- LINKS 701 arm markers (Letter, print at 100 %). Matches config.hpp "ARM MARKERS".
   python make_marker_sheet.py  ->  LINKS_arm_markers_letter.pdf   (needs reportlab)
Page 1: BRACE PANEL + LEFT-plate STRIP + 1.00 in check square + instructions. Page 2: spares."""
from reportlab.lib.pagesizes import letter
from reportlab.pdfgen import canvas
from reportlab.lib.colors import HexColor, black, white

IN = 72.0
COL = {'C': HexColor('#00E5FF'), 'M': HexColor('#FF00A0'), 'O': HexColor('#FF6600'), 'V': HexColor('#7F00FF')}
NAME = {'C': 'CYAN', 'M': 'MAGENTA', 'O': 'ORANGE', 'V': 'VIOLET'}
# ---- geometry (inches) -- keep in step with config.hpp ----
BRACE_S0, BRACE_S1, PLATE_Y = 4.22, 9.23, 2.875
PANEL_L, PANEL_W = 5.0, 5.0            # along the arm x across (from the LEFT plate's inner face)
BR_S, BR_DS, BR_DY, BR_LS, BR_LW = 6.725, 1.1125, 0.7125, 2.075, 1.275
STRIP_L, STRIP_H = 6.78, 0.75          # starts at the brace's axle-2 end; bottom edge on the brace top (t 0.25..1.0)
ST_S, ST_T, ST_LS, ST_LW = (5.6, 7.2, 8.8, 10.4), 0.63, 1.2, 0.6
ST_COLS = 'MOVC'                        # from the axle-2 end (chosen so same colours stay >= 32 px apart, incl. the old decal)


def cutmarks(c, x, y, w, h):
    c.setStrokeColor(black); c.setLineWidth(0.4)
    for cx, cy in ((x, y), (x + w, y), (x, y + h), (x + w, y + h)):
        sx = -1 if cx == x else 1; sy = -1 if cy == y else 1
        c.line((cx + sx * 0.05) * IN, cy * IN, (cx + sx * 0.25) * IN, cy * IN)
        c.line(cx * IN, (cy + sy * 0.05) * IN, cx * IN, (cy + sy * 0.25) * IN)


def label(c, x, y, text, size=7, rot=0, bold=False):
    c.saveState(); c.translate(x * IN, y * IN); c.rotate(rot)
    c.setFillColor(black); c.setFont('Helvetica-Bold' if bold else 'Helvetica', size); c.drawCentredString(0, 0, text)
    c.restoreState()


def brace_panel(c, x, y, title):
    """Looking DOWN at the brace, arm level: axle-3 (FlapJack) end at the TOP of the page, robot-LEFT on the left.
    x, y = lower-left corner of the 5.0 x 5.0 panel."""
    c.setFillColor(black); c.rect(x * IN, y * IN, PANEL_W * IN, PANEL_L * IN, stroke=0, fill=1)
    for (ds, dy, col) in ((-BR_DS, +BR_DY, 'C'), (+BR_DS, +BR_DY, 'M'), (-BR_DS, -BR_DY, 'O'), (+BR_DS, -BR_DY, 'V')):
        cx = x + (PLATE_Y - dy)                 # across: from the left plate edge
        cy = y + (BR_S + ds - BRACE_S0)         # along: from the axle-2 end
        c.setFillColor(COL[col]); c.rect((cx - BR_LW / 2) * IN, (cy - BR_LS / 2) * IN, BR_LW * IN, BR_LS * IN, stroke=0, fill=1)
        label_col = white if col in 'MV' else black
        c.setFillColor(label_col); c.setFont('Helvetica', 6); c.drawCentredString(cx * IN, (cy - BR_LS / 2 + 0.08) * IN, NAME[col])
    cutmarks(c, x, y, PANEL_W, PANEL_L)
    label(c, x + PANEL_W / 2, y + PANEL_L + 0.32, title, 9, bold=True)
    label(c, x + PANEL_W / 2, y + PANEL_L + 0.14, 'AXLE 3 END (FlapJack) - flush with the brace end', 7)
    label(c, x + PANEL_W / 2, y - 0.2, 'AXLE 2 END (gear) - flush with the brace end', 7)
    label(c, x - 0.14, y + PANEL_L / 2, 'LEFT ARM PLATE - push this edge against its inner face', 7, rot=90)
    label(c, x + PANEL_W + 0.14, y + PANEL_L / 2, 'RIGHT side: leaves 0.75 in for the FlapJack belt', 7, rot=-90)
    label(c, x + PANEL_W / 2, y - 0.34, 'BRACE TOP, looking down, arm pointing away from you. Panel 5.00 x 5.00 in.', 6.5)


def strip(c, x, y, title):
    """LEFT plate's INNER face, seen from the robot's centre (axle 3 to the RIGHT). x, y = lower-left corner."""
    c.setFillColor(black); c.rect(x * IN, y * IN, STRIP_L * IN, STRIP_H * IN, stroke=0, fill=1)
    for s, col in zip(ST_S, ST_COLS):
        cx = x + (s - BRACE_S0); cy = y + (ST_T - 0.25)
        c.setFillColor(COL[col]); c.rect((cx - ST_LS / 2) * IN, (cy - ST_LW / 2) * IN, ST_LS * IN, ST_LW * IN, stroke=0, fill=1)
        c.setFillColor(white if col in 'MV' else black); c.setFont('Helvetica', 6); c.drawCentredString(cx * IN, (cy - 0.04) * IN, NAME[col])
    cutmarks(c, x, y, STRIP_L, STRIP_H)
    label(c, x + STRIP_L / 2, y + STRIP_H + 0.3, title, 9, bold=True)
    label(c, x + STRIP_L / 2, y + STRIP_H + 0.13, 'TOP edge = top edge of the arm plate', 7)
    label(c, x + STRIP_L / 2, y - 0.17, 'BOTTOM edge sits on the brace top surface', 7)
    label(c, x - 0.13, y + STRIP_H / 2, 'AXLE 2', 6.5, rot=90)
    label(c, x + STRIP_L + 0.13, y + STRIP_H / 2, 'AXLE 3', 6.5, rot=-90)
    label(c, x + STRIP_L / 2, y - 0.31, 'Start flush with the brace AXLE-2 end. Strip 6.78 x 0.75 in.', 6.5)


c = canvas.Canvas('LINKS_arm_markers_letter.pdf', pagesize=letter)
c.setTitle('LINKS 701 arm markers - camera auto-calibration (Byte to Bite 2026)')
c.setFont('Helvetica-Bold', 13); c.drawString(0.55 * IN, 10.5 * IN, 'LINKS 701 arm markers - camera auto-calibration + self-check (Byte to Bite 2026)')
c.setFont('Helvetica', 8.2)
lines = [
    'Print at 100 % / Actual size on a COLOUR LASER printer, MATTE paper. The square at the right must measure 1.00 in. Cut on the black edge.',
    'BRACE PANEL: on the TOP face of the flat brace between the arm plates. Push the left edge against the LEFT plate, ends flush with the brace ends.',
    'STRIP: on the INNER face of the LEFT arm plate (the plate FARTHER from the RIGHT-corner camera), above the brace, bottom edge on the brace.',
    'There is NO mirrored strip for the LEFT-corner camera: the FlapJack belt runs in front of the RIGHT plate\'s inner face and hides it.',
    'With the camera on the LEFT corner, the brace panel + the old LEFT-FACE decal are used. Leave this strip on: it does no harm.',
    'Glue flat (spray adhesive / contact cement); no gloss tape over it. Not on returnable kit items. Keep wires and the belt off the blocks.',
    'KEEP the old forearm decals where they are (they are extra markers): measure their centre from axle 2 -> OLD_DECAL_* in config.hpp.',
    'Then: teach the 4 colours from THIS print in the AI Vision Utility (COLOR_RGB), run camera_test, press A (auto-calibration), paste the lines.',
    'Colours (hub-confirmed): CYAN #00E5FF  MAGENTA #FF00A0  ORANGE #FF6600  VIOLET #7F00FF. Glued paper = decal (hub); colour used',
    'functionally: rule 1.3.2.3.B. AI-drafted template: cite per the Engineering Notebook rules.']
for i, t in enumerate(lines):
    c.drawString(0.55 * IN, (10.25 - 0.145 * i) * IN, t)
brace_panel(c, 0.85, 3.25, 'BRACE PANEL (both camera corners)')
strip(c, 0.85, 1.05, 'STRIP - LEFT plate, inner face (camera on the RIGHT corner)')
c.setLineWidth(0.6); c.setStrokeColor(black); c.rect(6.7 * IN, 7.4 * IN, 1 * IN, 1 * IN)
label(c, 7.2, 7.22, 'must measure exactly 1.00 in', 7)
notes = ['Positions in config.hpp (arm terms):', 'brace blocks s 5.61 / 7.84 in from', 'axle 2, y +/-0.71 in, on the brace',
         'top (0.25 in above the axle line).', 'Strip blocks s 5.6 / 7.2 / 8.8 / 10.4,', '0.63 in above the axle line.', '',
         'Same 4 colours as the old decals:', 'the colour order was chosen so', 'equal colours stay >= 32 px apart.', '',
         'CAD study (Arm.stl, camera at', 'X 4.75 Y -7.48 Z 19.45 in, 48.9 deg', 'down, >= 20 deg inward): all 12', 'blocks in view at arm level; brace',
         '17-22 x 29-35 px, strip 14-18 x', '9-15 px, old decal ~18 x 4 px', '(seen almost edge-on).']
c.setFont('Helvetica', 7.3)
for i, t in enumerate(notes):
    c.drawString(6.35 * IN, (6.95 - 0.13 * i) * IN, t)
c.showPage()
c.setFont('Helvetica-Bold', 12); c.drawString(0.55 * IN, 10.5 * IN, 'LINKS 701 arm markers - SPARES (print at 100 %)')
brace_panel(c, 0.85, 4.9, 'BRACE PANEL (spare)')
strip(c, 0.85, 2.7, 'STRIP - LEFT plate, inner face (spare)')
c.setLineWidth(0.6); c.rect(6.7 * IN, 9.0 * IN, 1 * IN, 1 * IN); label(c, 7.2, 8.82, 'must measure exactly 1.00 in', 7)
c.showPage(); c.save()
print('wrote LINKS_arm_markers_letter.pdf')
