"""Two-slide results deck: completion vs. distance-to-optimum scatter (one series per method, built
one at a time) + the full results table. Values are the presentation's results table verbatim.

  python scatter_deck.py out.pptx
"""
import sys

from lxml import etree
from pptx import Presentation
from pptx.chart.data import XyChartData
from pptx.dml.color import RGBColor
from pptx.enum.chart import XL_CHART_TYPE, XL_LABEL_POSITION, XL_MARKER_STYLE, XL_TICK_LABEL_POSITION
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Emu, Inches, Pt

INK, INK2, MUTED, GRID = "16181D", "4A5260", "6C7A89", "E3E6EA"
CBBA, OTHER, REF, NAVY = "F2A541", "9AA3AE", "1B2A41", "1B2A41"
FONT = "Calibri"

# the user's table, verbatim: (method, collisions, closest, distance, x optimal, completion)
ROWS = [
    ("Preassigned slots, straight lines (no avoidance)", 370, 0.00, 54.0, 1.80, 100),
    ("Phase 1 ORCA, preassigned slots", 1, 0.68, 58.2, 1.94, 92),
    ("Phase 2 greedy", 398, 0.00, 19.2, None, 18),
    ("Phase 2 greedy + claims", 205, 0.04, 36.1, 1.21, 96),
    ("Phase 3 probabilistic", 574, 0.00, 44.0, 1.47, 36),
    ("Phase 3 probabilistic + claims", 196, 0.05, 52.6, 1.76, 48),
    ("Phase 3 probabilistic + ORCA", 0, 0.81, 53.5, 1.79, 31),
    ("Phase 3 probabilistic + claims + ORCA", 0, 0.80, 55.6, 1.86, 42),
    ("Phase 4 auction (base)", 388, 0.02, 49.8, 1.67, 54),
    ("Phase 4 auction + eps-scale", 126, 0.02, 48.7, 1.63, 52),
    ("Phase 4 auction + switch", 1467, 0.01, 111.2, 3.72, 45),
    ("Phase 4 decide-then-fly + ORCA", 0, 0.80, 43.9, 1.47, 43),
    ("Phase 5 CBBA", 45, 0.19, 31.6, 1.06, 100),
    ("Optimal assignment (centralized, straight lines)", None, None, 29.9, 1.00, 100),
]
# short on-chart labels; the Phase 3/4 cluster is named by one annotation instead of 7 overlapping labels
# (label, position, two lines?)
LABEL = {
    "Optimal assignment (centralized, straight lines)": ("Optimal", XL_LABEL_POSITION.LEFT, True),
    "Preassigned slots, straight lines (no avoidance)": ("Preassigned slots", XL_LABEL_POSITION.RIGHT, False),
    "Phase 1 ORCA, preassigned slots": ("Phase 1 ORCA", XL_LABEL_POSITION.RIGHT, False),
    "Phase 2 greedy + claims": ("Phase 2 greedy + claims", XL_LABEL_POSITION.BELOW, True),
    "Phase 4 auction + switch": ("Phase 4 auction + switch", XL_LABEL_POSITION.LEFT, False),
    "Phase 5 CBBA": ("Phase 5 CBBA", XL_LABEL_POSITION.ABOVE, True),
}
XMIN, XMAX, YMIN, YMAX = 0.5, 4.0, 0, 120

prs = Presentation()
prs.slide_width, prs.slide_height = Inches(13.333), Inches(7.5)
blank = prs.slide_layouts[6]


def text(slide, x, y, w, h, runs, size=16, color=INK, bold=False, align=PP_ALIGN.LEFT, anchor=MSO_ANCHOR.TOP, name=None):
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    if name:
        tb.name = name
    tf = tb.text_frame
    tf.word_wrap = True
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.vertical_anchor = anchor
    p = tf.paragraphs[0]
    p.alignment = align
    for r in runs if isinstance(runs, list) else [(runs, {})]:
        t, o = r
        run = p.add_run()
        run.text = t
        f = run.font
        f.name, f.size, f.bold = FONT, Pt(o.get("size", size)), o.get("bold", bold)
        f.color.rgb = RGBColor.from_string(o.get("color", color))
    return tb


# ---------------- slide 1: scatter
s = prs.slides.add_slide(blank)
text(s, 0.6, 0.35, 12.1, 0.7, "Only CBBA fills every formation at near-optimal distance", size=28, bold=True,
     color=NAVY, name="Title")
text(s, 0.6, 1.08, 12.1, 0.45, "Each dot is one method. Top left is best: every slot filled, shortest distance.",
     size=16, color=INK2, name="Subtitle")

# order of appearance: the target first, then the table's methods, CBBA last
order = [r for r in ROWS if r[0].startswith("Optimal")] + \
        [r for r in ROWS if r[4] is not None and not r[0].startswith(("Optimal", "Phase 5"))] + \
        [r for r in ROWS if r[0] == "Phase 5 CBBA"]
cd = XyChartData()
for r in order:
    cd.add_series(r[0]).add_data_point(r[4], r[5])
CX, CY, CW, CH = 0.45, 1.65, 12.45, 5.3
gf = s.shapes.add_chart(XL_CHART_TYPE.XY_SCATTER, Inches(CX), Inches(CY), Inches(CW), Inches(CH), cd)
gf.name = "Results scatter"
ch = gf.chart
ch.has_legend = False
ch.font.name, ch.font.size = FONT, Pt(13)
ch.font.color.rgb = RGBColor.from_string(INK2)

for i, r in enumerate(order):
    ser = ch.series[i]
    ser.format.line.fill.background()  # no connecting line
    m = ser.marker
    m.style = XL_MARKER_STYLE.CIRCLE
    if r[0] == "Phase 5 CBBA":
        m.size, col = 20, CBBA
    elif r[0].startswith("Optimal"):
        m.size, col = 26, None  # hollow ring: CBBA sits almost on top of it
    else:
        m.size, col = 14, OTHER
    if col:
        m.format.fill.solid(); m.format.fill.fore_color.rgb = RGBColor.from_string(col)
        m.format.line.color.rgb = RGBColor(0xFF, 0xFF, 0xFF); m.format.line.width = Pt(1.5)
    else:
        m.format.fill.background()
        m.format.line.color.rgb = RGBColor.from_string(REF); m.format.line.width = Pt(2.5)
    if r[0] in LABEL:
        name, pos, two = LABEL[r[0]]
        dl = ser.points[0].data_label
        tf = dl.text_frame
        tf.text = f"{name}\n{r[5]}%, {r[4]:.2f}×" if two else f"{name}  ({r[5]}%, {r[4]:.2f}×)"
        big = r[0] == "Phase 5 CBBA"
        for k, para in enumerate(tf.paragraphs):
            run = para.runs[0]
            run.font.name, run.font.size = FONT, Pt(15 if big else 12.5)
            run.font.bold = big or (two and k == 0)
            run.font.color.rgb = RGBColor.from_string(INK if big else INK2)
        dl.position = pos

va, ca = ch.value_axis, ch.category_axis  # value = y (completion), category = x (x optimal)
for ax, lo, hi, unit, fmt, title in ((ca, XMIN, XMAX, 0.5, '[<0.9]"";0.0"×"', "Distance flown ÷ optimal distance   (lower is better →  left)"),
                                     (va, YMIN, YMAX, 25, '0"%"', "Formation completion   (higher is better)")):
    ax.minimum_scale, ax.maximum_scale, ax.major_unit = lo, hi, unit
    ax.tick_labels.number_format, ax.tick_labels.number_format_is_linked = fmt, False
    ax.tick_labels.font.size, ax.tick_labels.font.name = Pt(12), FONT
    ax.tick_labels.font.color.rgb = RGBColor.from_string(INK2)
    ax.has_major_gridlines = True
    ax.major_gridlines.format.line.color.rgb = RGBColor.from_string(GRID)
    ax.major_gridlines.format.line.width = Pt(0.75)
    ax.format.line.color.rgb = RGBColor.from_string(GRID)
    ax.has_title = True
    ax.axis_title.text_frame.text = title
    rr = ax.axis_title.text_frame.paragraphs[0].runs[0]
    rr.font.size, rr.font.name, rr.font.bold = Pt(13), FONT, False
    rr.font.color.rgb = RGBColor.from_string(INK2)
ca.tick_label_position = XL_TICK_LABEL_POSITION.LOW
va.tick_label_position = XL_TICK_LABEL_POSITION.LOW
ca.axis_title.text_frame.text = "Distance flown ÷ optimal distance   (1.00× = optimal; lower is better)"
r0 = ca.axis_title.text_frame.paragraphs[0].runs[0]
r0.font.size, r0.font.name, r0.font.bold = Pt(13), FONT, False
r0.font.color.rgb = RGBColor.from_string(INK2)

# fixed plot-area layout so the annotation boxes can be placed in data coordinates
PL, PT, PW, PH = 0.085, 0.04, 0.895, 0.80
pa = ch._chartSpace.chart.plotArea
lay = pa.find(qn("c:layout"))
if lay is None:
    lay = etree.SubElement(pa, qn("c:layout")); pa.remove(lay); pa.insert(0, lay)
for c in list(lay):
    lay.remove(c)
ml = etree.SubElement(lay, qn("c:manualLayout"))
for tag, val in (("layoutTarget", "inner"), ("xMode", "edge"), ("yMode", "edge"),
                 ("x", PL), ("y", PT), ("w", PW), ("h", PH)):
    etree.SubElement(ml, qn(f"c:{tag}")).set("val", str(val))


def to_slide(xv, yv):
    fx = (xv - XMIN) / (XMAX - XMIN); fy = (yv - YMIN) / (YMAX - YMIN)
    return CX + CW * (PL + PW * fx), CY + CH * (PT + PH * (1 - fy))


# one name for the Phase 3/4 cluster (7 dots), placed below it
x0, y0 = to_slide(1.45, 29)
text(s, x0 - 0.1, y0 + 0.02, 4.2, 0.6, [("Phase 3 and 4 variants (7 methods)", {"bold": True, "color": INK2}),
     ("\nleave about half of each formation empty", {})], size=12.5, color=INK2, name="Cluster label")
# the ideal corner
text(s, 0.6, 7.02, 12.1, 0.3, "Phase 2 greedy is not shown: it fills only 18% of slots, so its distance has no ÷ optimal value in the table.",
     size=11, color=MUTED, name="Note")

s.notes_slide.notes_text_frame.text = (
    "Click 1: the axes and the ring at the top left, which is the centralized optimum: every slot filled at the shortest possible distance.\n"
    "Click 2: the other methods appear one by one. Preassigned slots fill everything but fly 80% too far. "
    "Phase 1 ORCA flies almost twice the optimal distance. Greedy with claims gets close, 96% at 1.21 times. "
    "The seven Phase 3 and 4 variants all leave about half of each formation empty, and auction with switching flies 3.7 times the optimum.\n"
    "Click 3: CBBA, which lands right on the optimum: 100% of slots filled at 1.06 times the optimal distance. "
    "Collisions are a separate question handled by ORCA underneath: CBBA has the fewest without avoidance, 45, and ORCA brings any method to zero.")

# ---------------- slide 2: the table
t = prs.slides.add_slide(blank)
text(t, 0.6, 0.35, 12.1, 0.7, "All results", size=28, bold=True, color=NAVY, name="Title")
text(t, 0.6, 1.08, 12.1, 0.45, "50 drones, 8 formations, one run each", size=16, color=INK2, name="Subtitle")
heads = ["Method", "Collisions", "Closest approach", "Distance per drone", "÷ optimal", "Formation completion"]
widths = [4.9, 1.3, 1.5, 1.6, 1.2, 1.6]
tbl = t.shapes.add_table(len(ROWS) + 1, 6, Inches(0.6), Inches(1.7), Inches(sum(widths)), Inches(0.36 * (len(ROWS) + 1))).table
for j, w in enumerate(widths):
    tbl.columns[j].width = Inches(w)
fmt = lambda r: [r[0], "-" if r[1] is None else str(r[1]), "-" if r[2] is None else f"{r[2]:.2f} m", f"{r[3]:.1f} m",
                 "-" if r[4] is None else f"{r[4]:.2f}", f"{r[5]}%"]
for i, vals in enumerate([heads] + [fmt(r) for r in ROWS]):
    tbl.rows[i].height = Inches(0.36)
    cb = i and ROWS[i - 1][0] == "Phase 5 CBBA"
    for j, v in enumerate(vals):
        c = tbl.cell(i, j)
        c.text = v
        c.margin_left = c.margin_right = Inches(0.08)
        c.margin_top = c.margin_bottom = Inches(0.02)
        c.vertical_anchor = MSO_ANCHOR.MIDDLE
        c.fill.solid()
        c.fill.fore_color.rgb = RGBColor.from_string(NAVY if i == 0 else ("FCEBCF" if cb else ("FFFFFF" if i % 2 else "F4F6F8")))
        p = c.text_frame.paragraphs[0]
        p.alignment = PP_ALIGN.LEFT if j == 0 else PP_ALIGN.CENTER
        f = p.runs[0].font
        f.name, f.size, f.bold = FONT, Pt(12.5), bool(i == 0 or cb)
        f.color.rgb = RGBColor(0xFF, 0xFF, 0xFF) if i == 0 else RGBColor.from_string(INK)
t.notes_slide.notes_text_frame.text = "The full results table, for questions."

prs.save(sys.argv[1])
print("wrote", sys.argv[1], "series order:", [r[0] for r in order])
