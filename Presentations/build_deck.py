"""Build the CS 3793 final presentation (16:9, dark navy/cyan theme)."""
import os
from pptx import Presentation
from pptx.util import Inches, Pt, Emu
from pptx.dml.color import RGBColor
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR, MSO_AUTO_SIZE
from pptx.enum.shapes import MSO_SHAPE
from pptx.oxml.ns import qn
from pptx.oxml.xmlchemy import OxmlElement

BASE = os.path.dirname(os.path.abspath(__file__))

NAVY = RGBColor(0x0A, 0x16, 0x28)
CARD = RGBColor(0x0E, 0x20, 0x38)
CARD2 = RGBColor(0x0B, 0x1B, 0x30)
STROKE = RGBColor(0x1E, 0x3A, 0x5F)
CYAN = RGBColor(0x22, 0xD3, 0xEE)
ORANGE = RGBColor(0xF5, 0x9E, 0x0B)
WHITE = RGBColor(0xF8, 0xFA, 0xFC)
BODY = RGBColor(0xD8, 0xE1, 0xEC)
MUTED = RGBColor(0x94, 0xA3, 0xB8)
GREEN = RGBColor(0x34, 0xD3, 0x99)
PURPLE = RGBColor(0xA7, 0x8B, 0xFA)
CORAL = RGBColor(0xFB, 0x71, 0x85)
DARK = RGBColor(0x08, 0x12, 0x22)

FONT = "Segoe UI"
FONT_SB = "Segoe UI Semibold"
SW, SH = 13.333, 7.5


def hexc(c):
    return str(c)


# ------------------------------------------------------------------ primitives
def add_bg(slide, name):
    slide.shapes.add_picture(os.path.join(BASE, name), 0, 0,
                             width=Inches(SW), height=Inches(SH))


def tb(slide, x, y, w, h):
    box = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = box.text_frame
    tf.word_wrap = True
    tf.auto_size = MSO_AUTO_SIZE.NONE
    tf.margin_left = 0
    tf.margin_right = 0
    tf.margin_top = 0
    tf.margin_bottom = 0
    return box, tf


def run(p, text, size=16, color=BODY, bold=False, font=FONT, italic=False):
    r = p.add_run()
    r.text = text
    r.font.name = font
    r.font.size = Pt(size)
    r.font.bold = bold
    r.font.italic = italic
    r.font.color.rgb = color
    return r


def text(slide, x, y, w, h, s, size=16, color=BODY, bold=False, font=FONT,
         align=PP_ALIGN.LEFT, anchor=MSO_ANCHOR.TOP, spacing=1.0, italic=False):
    box, tf = tb(slide, x, y, w, h)
    tf.vertical_anchor = anchor
    p = tf.paragraphs[0]
    p.alignment = align
    p.line_spacing = spacing
    run(p, s, size, color, bold, font, italic)
    return box


def rich(slide, x, y, w, h, runs, size=16, align=PP_ALIGN.LEFT,
         anchor=MSO_ANCHOR.TOP, spacing=1.05):
    box, tf = tb(slide, x, y, w, h)
    tf.vertical_anchor = anchor
    p = tf.paragraphs[0]
    p.alignment = align
    p.line_spacing = spacing
    for s, c, b in runs:
        run(p, s, size, c, b)
    return box


def card(slide, x, y, w, h, fill=CARD, line=STROKE, radius=0.06, line_w=1.0):
    shp = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE,
                                 Inches(x), Inches(y), Inches(w), Inches(h))
    shp.adjustments[0] = radius
    shp.fill.solid()
    shp.fill.fore_color.rgb = fill
    shp.line.color.rgb = line
    shp.line.width = Pt(line_w)
    shp.shadow.inherit = False
    shp.text_frame.text = ""
    return shp


def pill(slide, x, y, w, h, label, fill, fg, size=10, bold=True):
    shp = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE,
                                 Inches(x), Inches(y), Inches(w), Inches(h))
    shp.adjustments[0] = 0.5
    shp.fill.solid(); shp.fill.fore_color.rgb = fill
    shp.line.fill.background()
    shp.shadow.inherit = False
    tf = shp.text_frame
    tf.margin_left = 0; tf.margin_right = 0; tf.margin_top = 0; tf.margin_bottom = 0
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    p = tf.paragraphs[0]; p.alignment = PP_ALIGN.CENTER
    run(p, label, size, fg, bold)
    return shp


def bullet_para(p, char, color, marL=.25, indent=-.25, size=100):
    pPr = p._p.get_or_add_pPr()
    pPr.set("marL", str(Emu(int(Inches(marL)))))
    pPr.set("indent", str(Emu(int(Inches(indent)))))
    buClr = OxmlElement("a:buClr")
    srgb = OxmlElement("a:srgbClr"); srgb.set("val", hexc(color)); buClr.append(srgb)
    buFont = OxmlElement("a:buFont"); buFont.set("typeface", "Arial")
    buChar = OxmlElement("a:buChar"); buChar.set("char", char)
    pPr.append(buClr); pPr.append(buFont); pPr.append(buChar)


def bullets(slide, x, y, w, h, items, size=13.5, color=BODY,
            bullet_color=CYAN, space=6, spacing=1.02, char="•"):
    box, tf = tb(slide, x, y, w, h)
    for i, item in enumerate(items):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.space_after = Pt(space)
        p.line_spacing = spacing
        bullet_para(p, char, bullet_color, .24, -.24)
        if isinstance(item, str):
            run(p, item, size, color)
        else:
            for s, c, b in item:
                run(p, s, size, c, b)
    return box


def add_title(slide, title, subtitle=None):
    text(slide, .72, .30, 12.0, .62, title, 29, WHITE, True, FONT_SB, spacing=.95)
    if subtitle:
        text(slide, .75, .92, 12.0, .40, subtitle, 13, CYAN, False, FONT, spacing=1.0)


def add_notes(slide, s):
    slide.notes_slide.notes_text_frame.text = s


def img(slide, name, x, y, w=None, h=None):
    kw = {}
    if w is not None:
        kw["width"] = Inches(w)
    if h is not None:
        kw["height"] = Inches(h)
    return slide.shapes.add_picture(os.path.join(BASE, name), Inches(x), Inches(y), **kw)


def no_style_table(table):
    tblPr = table._tbl.tblPr
    for el in tblPr.findall(qn("a:tableStyleId")):
        tblPr.remove(el)
    table.first_row = False
    table.horz_banding = False


def cell_fill(cell, color):
    cell.fill.solid()
    cell.fill.fore_color.rgb = color


def cell_text(cell, s, size=11, color=WHITE, bold=False, align=PP_ALIGN.CENTER, font=FONT):
    cell.margin_left = Inches(.06); cell.margin_right = Inches(.06)
    cell.margin_top = Inches(.02); cell.margin_bottom = Inches(.02)
    cell.vertical_anchor = MSO_ANCHOR.MIDDLE
    tf = cell.text_frame
    tf.word_wrap = True
    p = tf.paragraphs[0]
    p.alignment = align
    r = p.add_run(); r.text = s
    r.font.name = font; r.font.size = Pt(size); r.font.bold = bold
    r.font.color.rgb = color


def stat(slide, x, y, w, big, label, color=CYAN, big_size=28, label_size=11):
    text(slide, x, y, w, .55, big, big_size, color, True, FONT_SB, spacing=.9)
    text(slide, x, y + .52, w, .55, label, label_size, BODY, False, FONT, spacing=1.0)


def arrow(slide, x, y, w=.28, h=.22):
    shp = slide.shapes.add_shape(MSO_SHAPE.RIGHT_ARROW,
                                 Inches(x), Inches(y), Inches(w), Inches(h))
    shp.fill.solid(); shp.fill.fore_color.rgb = CYAN
    shp.line.fill.background()
    shp.shadow.inherit = False
    shp.adjustments[0] = .45
    return shp


# ------------------------------------------------------------------ deck
prs = Presentation()
prs.slide_width = Inches(SW)
prs.slide_height = Inches(SH)
BLANK = prs.slide_layouts[6]


def new_slide(bg="bg_content.png"):
    s = prs.slides.add_slide(BLANK)
    add_bg(s, bg)
    return s


# ---------------------------------------------------------------- 1 title
s = new_slide("bg_title.png")
text(s, .85, 1.02, 7.4, 2.15,
     "Autonomous Drone\nNavigation Through\nUnknown Environments",
     38, WHITE, True, FONT_SB, spacing=.93)
text(s, .87, 3.28, 6.8, 1.0,
     "Five approaches — and a PPO-guided RRT hybrid — in unknown, obstacle-filled worlds",
     18, CYAN, False, FONT, spacing=1.06)
text(s, .87, 4.52, 7.4, .35,
     "DENNIS MORGAN  ·  BRANDON IKWUAGWU  ·  NOAH KIM  ·  KRISTIAN HIPOLITO",
     10.5, WHITE, False, FONT)
text(s, .87, 4.95, 6.5, .35, "CS 3793  ·  FINAL PRESENTATION  ·  NOVEMBER 2026",
     10.5, ORANGE, True, FONT)
img(s, "drone_icon.png", 8.55, 1.48, 3.95, 3.95)
add_notes(s, "Welcome. This is the final presentation for our drone navigation project. "
             "The midterm compared four methods on preliminary runs; the final adds a fifth method, "
             "a PPO-guided RRT hybrid, and replaces the small samples with a 500-flight benchmark. "
             "The headline is that planning still beats reactive learning in clutter, and the hybrid "
             "improves planning efficiency more than it improves reliability.")

# ---------------------------------------------------------------- 2 progress
s = new_slide()
add_title(s, "From midterm to final",
          "Larger samples, one new method, and a more honest picture of what works.")
card(s, .7, 1.38, 5.75, 3.55, CARD2)
text(s, .98, 1.62, 4.8, .35, "MIDTERM", 12, MUTED, True, FONT_SB)
bullets(s, .98, 2.08, 5.05, 3.1, [
    [("Methods: ", CYAN, True), ("4 — A*, RRT, PPO, SAC", BODY, False)],
    [("Evaluation: ", CYAN, True), ("10 episodes per method, per layout", BODY, False)],
    [("Evidence: ", CYAN, True), ("a single 20-trial overview chart", BODY, False)],
    [("Hybrid: ", CYAN, True), ("proposed, not implemented", BODY, False)],
], 13.5, space=12)
text(s, .98, 4.28, 5.1, .35, "Read: directional, not decisive.", 10, MUTED, False, FONT, italic=True)
card(s, 6.82, 1.38, 5.8, 3.55, CARD)
text(s, 7.1, 1.62, 5.0, .35, "FINAL", 12, CYAN, True, FONT_SB)
bullets(s, 7.1, 2.08, 5.1, 3.1, [
    [("Methods: ", GREEN, True), ("5 — adds the PPO-guided RRT hybrid", BODY, False)],
    [("Evaluation: ", GREEN, True), ("50 seeds per method, per density", BODY, False)],
    [("Evidence: ", GREEN, True), ("500 controlled flights, confidence intervals, paired tests", BODY, False)],
    [("Hybrid: ", GREEN, True), ("implemented, benchmarked, and ablated", BODY, False)],
], 13.5, bullet_color=GREEN, space=12)
text(s, 7.1, 4.28, 5.1, .35, "Read: enough seeds to rank the methods.", 10, MUTED, False, FONT, italic=True)
card(s, .7, 5.68, 11.92, .86, RGBColor(0x10, 0x2A, 0x3C))
rich(s, 1.0, 5.86, 11.3, .55,
     [("Some midterm numbers moved down when the sample grew. ", WHITE, True),
      ("The final deck reports the 50-seed result, not the most flattering one.", CYAN, False)],
     13.5)
add_notes(s, "This slide frames the final against the midterm. We doubled the methods and quintupled the seed count. "
             "The midterm's 20-trial chart looked stronger for some methods; with 50 seeds, A* and PPO separate "
             "from RRT and SAC on medium, and every method drops sharply on extreme. The hybrid is no longer a proposal: "
             "it is implemented, benchmarked on the same seeds, and ablated against plain RRT.")

# ---------------------------------------------------------------- 3 project + problem
s = new_slide()
add_title(s, "Project description",
          "Autonomous navigation in a world the drone has never seen.")
bullets(s, .75, 1.34, 7.55, 4.1, [
    [("Research area: ", CYAN, True),
     ("autonomous drone navigation in unknown, obstacle-filled environments; reinforcement learning for autonomous vehicles.", BODY, False)],
    [("Goal: ", CYAN, True),
     ("fly a simulated quadcopter from start to goal with no map and no GPS, avoiding obstacles on the way.", BODY, False)],
    [("Approach: ", CYAN, True),
     ("five methods on identical worlds — A*, RRT, PPO, SAC, and a PPO-guided RRT hybrid.", BODY, False)],
    [("Tools: ", CYAN, True),
     ("gym-pybullet-drones on PyBullet, Stable-Baselines3, NumPy, custom occupancy-grid planners.", BODY, False)],
], 14, space=12)
card(s, 8.75, 1.25, 3.95, 4.0, CARD2)
img(s, os.path.join("extracted", "p04_1_580x525.jpeg"), 8.98, 1.46, 3.5)
text(s, 8.98, 4.78, 3.55, .35, "PyBullet: 10 × 10 m arena, 36 obstacles, one Crazyflie.",
     9.5, MUTED, False, FONT)
card(s, .75, 5.66, 11.95, .9, RGBColor(0x10, 0x2A, 0x3C))
rich(s, 1.02, 5.84, 11.4, .6,
     [("Research question: ", CYAN, True),
      ("How can a drone navigate through an environment it has no map of, avoid obstacles, and reach its target?", WHITE, False)],
     14)
add_notes(s, "The research question is unchanged from the midterm. GPS tells a vehicle where it is and where the goal is, "
             "but not what lies between. Our drone gets only 24 short-range range readings, builds its own local map, and must "
             "reach the far corner. The five methods differ in how they turn that sensing into motion: two planners, two "
             "reactive policies, and a hybrid.")

# ---------------------------------------------------------------- 4 environment
s = new_slide()
add_title(s, "Experimental environment",
          "One simulator, one sensor, one controller — every method.")
bullets(s, .75, 1.35, 3.7, 4.6, [
    [("Arena: ", CYAN, True), ("10 × 10 m; start (-4, -4) → goal (4, 4); 0.5 m fixed altitude.", BODY, False)],
    [("Sensing: ", CYAN, True), ("24-ray simulated lidar, 3 m range; online 0.25 m occupancy grid.", BODY, False)],
    [("Control: ", CYAN, True), ("48 Hz DSLPID; 90 s per episode.", BODY, False)],
    [("Layouts: ", CYAN, True), ("14 boxes (medium), 36 (extreme); seed 0 shown.", BODY, False)],
    [("No map, no GPS: ", CYAN, True), ("range readings are the only environment input.", BODY, False)],
], 12.5, space=9)
img(s, "fig_layouts.png", 4.55, 1.28, 8.35)
text(s, .75, 5.62, 11.9, .38, "The same 50 procedural seeds are replayed for every method and both densities.",
     11, MUTED, False, FONT)
card(s, .75, 6.04, 11.95, .58, RGBColor(0x10, 0x2A, 0x3C))
text(s, .98, 6.17, 11.5, .3,
     "Difficulty is controlled by obstacle count, not by weakening the physics or the success criteria.",
     11.5, CYAN, True)
add_notes(s, "This is the same simulator as the midterm, but the layouts are now evaluated systematically. "
             "Medium has 14 boxes, extreme has 36; the drone starts bottom-left and must reach top-right. "
             "The sensor is deliberately short-range: 3 metres. That is the root of most extreme failures, because a box "
             "can be invisible until the drone is already committed to a corridor.")

# ---------------------------------------------------------------- 4b data
s = new_slide()
add_title(s, "Datasets: generated worlds and logged flights",
          "No external dataset — every training and evaluation sample is generated in the simulator.")
data_cards = [
    ("TRAINING DATA", "2.0M / 600k", "PPO / SAC environment steps", CYAN,
     "Online rollouts in randomized worlds. The policy sees a 124-D observation: 24 range rays plus goal, velocity "
     "and action memory over four time offsets. Reward is the only supervision."),
    ("EVALUATION DATA", "100", "fixed layouts", GREEN,
     "Seeds 0–49 at two densities: 14 boxes (medium) and 36 (extreme). Every method replays exactly the same "
     "100 layouts."),
    ("RESULTS DATA", "500", "benchmark flights", ORANGE,
     "5 methods × 100 layouts, up to 90 s each. Per-seed CSVs record success, collisions, stuck events, time, "
     "path ratio and replans; planner logs add tree nodes."),
]
for k, (label, big, sub, color, body) in enumerate(data_cards):
    x = .7 + k * 4.03
    card(s, x, 1.42, 3.82, 3.65, CARD2 if k == 1 else CARD)
    text(s, x + .22, 1.62, 3.4, .3, label, 9.5, color, True, FONT_SB)
    text(s, x + .22, 1.98, 3.45, .7, big, 28, color, True, FONT_SB, spacing=.9)
    text(s, x + .22, 2.66, 3.4, .3, sub, 10.5, BODY, False, FONT)
    text(s, x + .22, 3.12, 3.45, 1.7, body, 10.8, BODY, False, FONT, spacing=1.03)
    text(s, x + .22, 4.52, 3.45, .3, ["No labels or expert demos.",
                                      "Fixed before the final runs.",
                                      "Per-seed rows, not just means."][k],
         9.2, MUTED, False, FONT, italic=True)
card(s, .7, 5.32, 11.95, 1.32, RGBColor(0x10, 0x2A, 0x3C))
rich(s, .98, 5.48, 11.45, .35,
     [("TRAIN / TEST SEPARATION  ", MUTED, True),
      ("Training seeds start at 100,000; evaluation uses 0–49 — no benchmark world is trained on.", WHITE, False)],
     11.2)
text(s, .98, 5.95, 11.45, .55,
     "SAC checkpoint screening used 10-seed previews; the final 50-seed table reports every seed. "
     "Training worlds are randomized and wind is on; the benchmark is fixed and wind-free.",
     9.5, MUTED, False, FONT, spacing=1.02)
add_notes(s, "Everything in this project is generated in simulation; there is no external dataset. Training is online: "
             "PPO collects 2 million environment steps and SAC 600k steps from randomized worlds. Evaluation is a fixed "
             "set of 100 layouts, seeds 0–49 at two densities, and every method replays exactly the same layouts. That "
             "gives 500 benchmark flights and ten per-seed CSVs. Training seeds start at 100,000, so they never collide "
             "with the evaluation seeds. One caveat: SAC's checkpoint was chosen using 10-seed previews, and the final "
             "table reports the full 50 seeds rather than hiding that.")

# ---------------------------------------------------------------- 5 protocol & metrics
s = new_slide()
add_title(s, "Evaluation protocol & metrics",
          "Every number comes from the same 500-flight benchmark.")
card(s, .7, 1.36, 6.05, 4.95, CARD2)
text(s, .98, 1.58, 5.4, .35, "PROTOCOL", 11, MUTED, True, FONT_SB)
bullets(s, .98, 2.02, 5.45, 4.1, [
    [("50 seeds ", CYAN, True), ("per density; one episode per seed; 90 s simulated limit.", BODY, False)],
    [("Success: ", CYAN, True), ("within 0.30 m of the goal.", BODY, False)],
    [("Failure: ", CYAN, True), ("obstacle contact, flip, fall below 0.15 m, leaving the arena, or a 3 s stall.", BODY, False)],
    [("Wind: ", CYAN, True), ("benchmark is wind-free; randomized wind was used only in RL training.", BODY, False)],
    [("Fairness: ", CYAN, True), ("same PID, sensor, grid, limits and seeds for every method.", BODY, False)],
], 13, space=11)
text(s, .98, 5.62, 5.4, .25, "RUN CONDITIONS", 9, MUTED, True, FONT_SB)
text(s, .98, 5.9, 5.4, .3, "No GUI  ·  wind = 0  ·  one environment at a time", 11, WHITE, False, FONT)
metrics = [
    ("Success rate", "Seeds that reach the goal without collision or stall."),
    ("Path ratio", "Flown distance ÷ 11.31 m straight line. 1.0 is ideal."),
    ("Time to goal", "Seconds for successful flights."),
    ("Failures", "Collisions, stuck events and replans per episode."),
]
for k, (head, body) in enumerate(metrics):
    cx = 7.0 + (k % 2) * 2.87
    cy = 1.42 + (k // 2) * 1.72
    card(s, cx, cy, 2.7, 1.55, CARD)
    text(s, cx + .18, cy + .18, 2.35, .3, head, 13, CYAN, True, FONT_SB)
    text(s, cx + .18, cy + .55, 2.35, .9, body, 10.5, BODY, False, FONT, spacing=1.0)
card(s, 7.0, 5.0, 5.57, 1.3, RGBColor(0x10, 0x2A, 0x3C))
rich(s, 7.2, 5.17, 5.2, 1.0,
     [("Planner-specific: ", CYAN, True),
      ("total tree nodes per episode and nodes per plan, used to compare the hybrid against RRT.", BODY, False)],
     11.5)
add_notes(s, "The protocol is the part that makes the comparison fair. Every method runs the same seeds, the same sensor, "
             "the same low-level PID, and the same failure tests. A flight counts as a success only if it gets within 30 cm "
             "of the goal; touching a box, flipping, falling, leaving the arena, or stalling for three seconds is a failure. "
             "Path ratio and time are computed over successful episodes only. The planners also report tree nodes, which is "
             "the metric that isolates the hybrid's sampling efficiency.")

# ---------------------------------------------------------------- 6 five methods
s = new_slide()
add_title(s, "Five methods",
          "Four baselines and the hybrid extension proposed at midterm.")
methods = [
    ("01", "A* path planning", CYAN,
     "Grid search with online replanning. Unknown cells are assumed free; paths are segment-validated; the follower slows near clutter.",
     "98% medium  ·  54% extreme"),
    ("02", "RRT planning", ORANGE,
     "Goal-biased random tree with three inflation levels, RRT* parent selection, 80 shortcut iterations, and a boundary margin.",
     "84% medium  ·  52% extreme"),
    ("03", "PPO learning", PURPLE,
     "Map-free policy: 124-D sensor, goal and velocity history → 2-D position offset. 2M steps with curriculum and shaped rewards.",
     "98% medium  ·  30% extreme"),
    ("04", "SAC learning", CORAL,
     "Maximum-entropy policy with the same observation and reward; randomized wind during training. Selected 100k checkpoint.",
     "82% medium  ·  18% extreme"),
    ("05", "PPO + RRT hybrid", GREEN,
     "PPO proposes 35% of RRT samples; every edge and shortcut is RRT-validated; only the validated path is flown.",
     "94% medium  ·  46% extreme"),
]
for k, (num, head, color, body, result) in enumerate(methods):
    if k < 3:
        x, y = .7 + k * 4.08, 1.35
    else:
        x, y = .7 + (k - 3) * 4.08, 3.92
    card(s, x, y, 3.85, 2.35, CARD if k < 4 else RGBColor(0x0E, 0x2E, 0x36),
         STROKE if k < 4 else GREEN)
    pill(s, x + .18, y + .18, .46, .34, num, color if k < 4 else GREEN, NAVY, 10)
    text(s, x + .76, y + .17, 2.95, .4, head, 15.5, color if k < 4 else GREEN, True, FONT_SB)
    text(s, x + .2, y + .70, 3.45, 1.1, body, 10.5, BODY, False, FONT, spacing=1.0)
    text(s, x + .2, y + 1.92, 3.45, .3, result, 10, WHITE, True, FONT)
card(s, 8.86, 3.92, 3.85, 2.35, CARD2)
text(s, 9.08, 4.14, 3.4, .35, "COMMON GROUND", 10.5, MUTED, True, FONT_SB)
text(s, 9.08, 4.55, 3.4, 1.45,
     "All five are standalone scripts. Identical simulator, sensor, PID, failure checks and evaluation seeds.",
     12, WHITE, False, FONT, spacing=1.05)
pill(s, 9.08, 5.82, 1.25, .3, "NEW IN FINAL", RGBColor(0x14, 0x3A, 0x33), GREEN, 8.5)
add_notes(s, "Here is the method lineup. A* and RRT are classical planners; PPO and SAC are reactive policies that never "
             "build a map; the hybrid is new. The key distinction is authority: A*, RRT and the hybrid fly paths that have "
             "been checked on the grid, while PPO and SAC output a position offset directly from the sensor history. "
             "The percentages are the 50-seed success rates, and they already show the main pattern: medium clutter is "
             "nearly solved, extreme clutter is not.")

# ---------------------------------------------------------------- 7 what changed
s = new_slide()
add_title(s, "What changed since the midterm",
          "Targeted fixes, not a new simulator.")
rows = [
    ("A*", CYAN, "Unknown-cell cost, segment-based path validation, adaptive follower, geofence clamp",
     "98% / 54%"),
    ("RRT", ORANGE, "Three inflation levels, RRT* cheapest-parent selection, 80 random shortcuts, boundary margin",
     "84% / 52%"),
    ("PPO", PURPLE, "2M steps, γ = 0.9985, 50 s training episodes, curriculum, clearance + smoothness rewards",
     "98% / 30%"),
    ("SAC", CORAL, "Same recipe plus randomized wind; training unstable after ~120k steps",
     "82% / 18%*"),
    ("Hybrid", GREEN, "PPO-biased sampling, validated RRT edges, RRT* parents, random shortcutting",
     "94% / 46%"),
]
shape = s.shapes.add_table(6, 3, Inches(.7), Inches(1.4), Inches(11.95), Inches(4.15))
t = shape.table
no_style_table(t)
t.columns[0].width = Inches(1.55)
t.columns[1].width = Inches(6.55)
t.columns[2].width = Inches(3.85)
t.rows[0].height = Inches(.47)
for i in range(1, 6):
    t.rows[i].height = Inches(.73)
for j, h in enumerate(["Method", "Change since midterm", "50-seed success  (medium / extreme)"]):
    cell = t.cell(0, j)
    cell_fill(cell, RGBColor(0x12, 0x31, 0x4F))
    cell_text(cell, h, 10.5, CYAN, True, PP_ALIGN.LEFT if j == 1 else PP_ALIGN.CENTER, FONT_SB)
for i, (name, color, change, result) in enumerate(rows, start=1):
    bg = CARD if i % 2 else CARD2
    if name == "Hybrid":
        bg = RGBColor(0x0E, 0x2E, 0x36)
    for j in range(3):
        cell = t.cell(i, j)
        cell_fill(cell, bg)
    cell_text(t.cell(i, 0), name, 13, color, True, PP_ALIGN.LEFT, FONT_SB)
    cell_text(t.cell(i, 1), change, 11.5, BODY, False, PP_ALIGN.LEFT)
    cell_text(t.cell(i, 2), result, 12.5, WHITE if name != "Hybrid" else GREEN,
              name == "Hybrid", PP_ALIGN.CENTER, FONT_SB)
card(s, .7, 5.82, 11.95, .82, RGBColor(0x10, 0x2A, 0x3C))
rich(s, .98, 5.99, 11.4, .5,
     [("Biggest win: ", CYAN, True), ("PPO's medium success rose from 85% to 98%.   ", WHITE, False),
      ("Biggest surprise: ", ORANGE, True), ("SAC's 600k endpoint fell to 11% in training.", WHITE, False)],
     11.5)
text(s, 11.2, 5.58, 1.4, .22, "* selected 100k checkpoint", 8, MUTED, False, FONT, PP_ALIGN.RIGHT)
add_notes(s, "This slide is the engineering summary. A* got more conservative about unmapped cells and checks whole segments. "
             "RRT got better inflation and parent selection. PPO got the largest redesign: longer horizon, longer training "
             "episodes, a curriculum that ramps into dense and extreme worlds, and extra clearance and smoothness penalties. "
             "SAC got the same recipe plus wind, but it became unstable. The hybrid is the new implementation. The result "
             "column is the 50-seed medium/extreme success rate.")

# ---------------------------------------------------------------- 8 hybrid mechanism
s = new_slide()
add_title(s, "Novel approach: PPO-guided RRT",
          "Hypothesis: a learned sampling prior cuts tree size without weakening geometric safety.")
rich(s, .75, 1.38, 11.95, .32,
     [("RESEARCH APPROACH  ", MUTED, True),
      ("Benchmark four baselines", BODY, False), ("  →  ", CYAN, True),
      ("diagnose RRT sampling waste", BODY, False), ("  →  ", CYAN, True),
      ("add a PPO prior inside validated RRT", BODY, False), ("  →  ", CYAN, True),
      ("paired 50-seed test", BODY, False)],
     11, spacing=1.0)
stages = [
    ("PPO policy", "Scores a direction from a promising tree node.", CYAN),
    ("Directed sample", "Target 0.6–2.0 m ahead, with lateral noise.", CYAN),
    ("RRT tree", "Grows one 0.5 m step; checks the inflated grid.", GREEN),
    ("Validated path", "PID follows it; replan at ~8 Hz.", ORANGE),
]
for k, (head, body, color) in enumerate(stages):
    x = .7 + k * 3.08
    card(s, x, 1.78, 2.72, 1.42, CARD)
    text(s, x + .18, 1.94, 2.36, .35, head, 14.5, color, True, FONT_SB)
    text(s, x + .18, 2.36, 2.38, .72, body, 10.5, BODY, False, FONT, spacing=1.0)
    if k < 3:
        arrow(s, x + 2.78, 2.38)
text(s, .75, 3.42, 3.0, .3, "SAMPLE MIX", 9.5, MUTED, True, FONT_SB)
pill(s, .75, 3.75, 1.32, .34, "PPO  35%", RGBColor(0x0E, 0x2E, 0x36), GREEN, 10)
pill(s, 2.18, 3.75, 1.45, .34, "GOAL  15%", RGBColor(0x12, 0x31, 0x4F), CYAN, 10)
pill(s, 3.74, 3.75, 1.55, .34, "UNIFORM  50%", RGBColor(0x12, 0x31, 0x4F), BODY, 10)
text(s, 5.6, 3.72, 7.0, .4,
     "RRT* cheapest-parent selection  +  80 random shortcut iterations  →  shorter validated route",
     11, MUTED, False, FONT)
bullets(s, .75, 4.5, 11.9, 1.5, [
    [("Validation is unchanged. ", GREEN, True),
     ("Every tree edge and every shortcut passes the same occupancy-grid check as plain RRT.", BODY, False)],
    [("PPO is a prior, not a pilot. ", GREEN, True),
     ("The learned action proposes samples; it never commands the drone directly.", BODY, False)],
    [("Graceful fallback. ", GREEN, True),
     ("With --no-ppo or a missing model, the same script runs plain RRT.", BODY, False)],
], 13, space=8)
card(s, .75, 6.02, 11.9, .52, RGBColor(0x10, 0x2A, 0x3C))
rich(s, 1.0, 6.13, 11.4, .3,
     [("Measured effect: ", CYAN, True),
      ("0.73× / 0.91× median nodes per plan; 14/17 shared extreme successes shorter.", GREEN, True)],
     11.5)
add_notes(s, "This is our novel contribution. The hypothesis was that a learned sampling prior could cut tree size without "
             "weakening geometric safety. The approach was incremental: benchmark the four baselines, diagnose where RRT "
             "wastes samples, add PPO as a prior inside RRT while keeping RRT's validation, then test on paired seeds. "
             "Standard RRT spends most of its samples in empty space or in directions that dead-end. "
             "We ask the PPO policy for a direction from a promising node, usually the frontier node closest to the goal, "
             "and turn that into a sample a short distance ahead. Thirty-five percent of samples are PPO-directed; fifteen "
             "percent are goal-biased; the rest are uniform. The critical safety property is that PPO only changes where the "
             "tree grows. Every edge is still checked on the inflated grid, and only the validated tree path is flown. "
             "That is why the hybrid inherits RRT's safety checks rather than PPO's failure modes.")

# ---------------------------------------------------------------- 9 results table
s = new_slide()
add_title(s, "Final benchmark: 50 seeds per density",
          "500 flights, no wind, identical success and failure rules.")
data = [
    ("medium", "A*", "49/50 (98%)", "1", "0", "1.09", "9.4", "–"),
    ("medium", "RRT", "42/50 (84%)", "7", "1", "1.34", "11.3", "923"),
    ("medium", "PPO", "49/50 (98%)", "1", "0", "1.16", "9.3", "–"),
    ("medium", "SAC", "41/50 (82%)", "8", "0", "1.34", "13.3", "–"),
    ("medium", "Hybrid", "47/50 (94%)", "2", "1", "1.36", "12.0", "1077"),
    ("extreme", "A*", "27/50 (54%)", "21", "2", "1.46", "16.4", "–"),
    ("extreme", "RRT", "26/50 (52%)", "24", "0", "1.82", "22.4", "2958"),
    ("extreme", "PPO", "15/50 (30%)", "34", "1", "1.20", "9.7", "–"),
    ("extreme", "SAC", "9/50 (18%)", "33", "5", "1.54", "15.4", "–"),
    ("extreme", "Hybrid", "23/50 (46%)", "26", "1", "1.51", "16.7", "3110"),
]
shape = s.shapes.add_table(11, 8, Inches(.7), Inches(1.3), Inches(11.95), Inches(4.6))
t = shape.table
no_style_table(t)
widths = [1.0, 1.9, 1.75, 1.25, 1.1, 1.3, 1.2, 1.45]
for j, w in enumerate(widths):
    t.columns[j].width = Inches(w)
t.rows[0].height = Inches(.44)
for i in range(1, 11):
    t.rows[i].height = Inches(.4)
headers = ["Density", "Method", "Success", "Collisions", "Stuck", "Path ratio", "Time (s)", "Tree nodes"]
for j, h in enumerate(headers):
    cell = t.cell(0, j)
    cell_fill(cell, RGBColor(0x12, 0x31, 0x4F))
    cell_text(cell, h, 10, CYAN, True, PP_ALIGN.LEFT if j in (0, 1) else PP_ALIGN.CENTER, FONT_SB)
mcol = {"A*": CYAN, "RRT": ORANGE, "PPO": PURPLE, "SAC": CORAL, "Hybrid": GREEN}
for i, row in enumerate(data, start=1):
    den, name = row[0], row[1]
    bg = CARD if i % 2 else CARD2
    if name == "Hybrid":
        bg = RGBColor(0x0E, 0x2E, 0x36)
    for j in range(8):
        cell_fill(t.cell(i, j), bg)
    cell_text(t.cell(i, 0), den.capitalize(), 9, MUTED, False, PP_ALIGN.LEFT)
    cell_text(t.cell(i, 1), name, 11, mcol[name], name == "Hybrid", PP_ALIGN.LEFT, FONT_SB)
    success_bold = (name in ("A*", "PPO") and den == "medium") or (name == "A*" and den == "extreme")
    cell_text(t.cell(i, 2), row[2], 11, CYAN if success_bold else WHITE, success_bold, PP_ALIGN.CENTER, FONT_SB if success_bold else FONT)
    for j, val in zip([3, 4, 5, 6, 7], row[3:]):
        cell_text(t.cell(i, j), val, 10.5, BODY if j < 7 else (GREEN if name in ("RRT", "Hybrid") else MUTED),
                  False, PP_ALIGN.CENTER)
text(s, .75, 5.98, 11.9, .35,
     "Path ratio and time are means over successful flights; tree nodes are mean totals per episode.",
     9.5, MUTED, False, FONT)
card(s, .7, 6.32, 11.95, .45, RGBColor(0x10, 0x2A, 0x3C), line=STROKE)
rich(s, .98, 6.42, 11.4, .3,
     [("A* wins overall. ", CYAN, True),
      ("PPO wins medium among learned policies. ", PURPLE, True),
      ("The hybrid trades a little success for shorter extreme routes.", GREEN, True)],
     11.5)
add_notes(s, "This is the complete 50-seed table. A* is the strongest overall: 98% medium and 54% extreme, with the shortest "
             "paths and the fewest collisions on extreme. PPO matches A* on medium at 98%, but drops to 30% extreme. SAC is "
             "the weakest at 82%/18%; the table uses its selected 100k checkpoint, which I will explain later. The hybrid is "
             "94% medium and 46% extreme. Notice the collision column on extreme: 21 to 34 collisions out of 50 for every "
             "method. Contact, not timeout, is the dominant failure mode.")

# ---------------------------------------------------------------- 10 success chart
s = new_slide()
add_title(s, "Success: medium is nearly solved, extreme is not",
          "A* and PPO reach 98% on medium; no method passes 54% on extreme.")
card(s, .65, 1.33, 8.5, 5.15, CARD2)
img(s, "fig_success.png", .88, 1.55, 8.05)
text(s, .9, 5.12, 8.0, .3, "Success = goal reached without collision, flip, fall, arena exit, or stall.",
     9.5, MUTED, False, FONT)
text(s, .9, 5.5, 8.0, .3, "50 seeds per density; 95% Wilson intervals are roughly ±10 points.",
     9.5, MUTED, False, FONT)
card(s, 9.35, 1.33, 3.3, 5.15, CARD)
stat(s, 9.62, 1.62, 2.8, "98%", "A* and PPO, medium", CYAN, 30)
stat(s, 9.62, 2.85, 2.8, "54%", "A*, extreme", ORANGE, 30)
stat(s, 9.62, 4.08, 2.8, "46%", "hybrid, extreme", GREEN, 30)
text(s, 9.62, 5.42, 2.8, .9, "Both learned policies fall below the planners on extreme.",
     10.5, BODY, False, FONT, spacing=1.0)
add_notes(s, "The success chart makes the two-regime story clear. On medium, A* and PPO are both at 98%; RRT and the hybrid "
             "are close behind at 84% and 94%. On extreme, the ceiling collapses: A* leads at 54%, RRT is 52%, the hybrid is "
             "46%, and the reactive policies are 30% and 18%. With 50 seeds the confidence intervals are still about ten "
             "points wide, so differences of two or three episodes are not decisive. The large gaps are.")

# ---------------------------------------------------------------- 11 path efficiency
s = new_slide()
add_title(s, "Path efficiency: A* is shortest; the hybrid beats RRT in clutter",
          "Path ratio = flown distance ÷ 11.31 m straight line; only successful flights are counted.")
card(s, .65, 1.33, 8.5, 5.15, CARD2)
img(s, "fig_path_ratio.png", .88, 1.42, 8.05)
text(s, .9, 5.12, 8.0, .3, "Lower is better. A* also has the shortest extreme routes (1.46).",
     9.5, MUTED, False, FONT)
text(s, .9, 5.48, 8.0, .3, "Path ratio rewards direct flight, not speed; a slow direct route can still look efficient.",
     9.5, MUTED, False, FONT)
card(s, 9.35, 1.33, 3.3, 5.15, CARD)
stat(s, 9.62, 1.62, 2.8, "1.09", "A*, medium — shortest overall", CYAN, 28)
stat(s, 9.62, 2.78, 2.8, "1.16", "PPO, medium — best learned policy", PURPLE, 28)
text(s, 9.62, 3.98, 2.85, .45, "1.36  vs  1.59", 22, GREEN, True, FONT_SB)
text(s, 9.62, 4.44, 2.85, .55, "hybrid vs RRT on 17 extreme seeds both solve", 10.5, BODY, False, FONT)
text(s, 9.62, 5.10, 2.85, .7, "14/17 shorter\nsign test p = 0.013", 12, WHITE, True, FONT_SB, spacing=1.05)
add_notes(s, "Path ratio measures how much extra distance the drone flies. A* is the clear winner at 1.09 on medium and "
             "1.46 on extreme. PPO is the best learned policy on medium at 1.16, although it succeeds less often. The most "
             "interesting comparison is the hybrid versus RRT on the 17 extreme seeds that both solve: the hybrid averages "
             "1.36 and RRT 1.59, and the hybrid is shorter on 14 of 17, with a sign-test p-value of 0.013. That is a real "
             "effect, not just a difference in which seeds happened to succeed. But it applies only to the shared successes; "
             "RRT still solves more extreme seeds overall.")

# ---------------------------------------------------------------- 12 hybrid efficiency
s = new_slide()
add_title(s, "Hybrid: smaller trees per plan, shorter extreme routes",
          "The sampling prior works; the success rate remains a trade-off.")
card(s, .65, 1.3, 12.05, 4.5, CARD2)
img(s, "fig_hybrid_efficiency.png", 1.0, 1.42, 11.35)
vals = [
    ("0.73× / 0.91×", "median nodes per plan\n(medium / extreme)", CYAN),
    ("0.97× / 0.99×", "aggregate nodes per plan\n(all plans)", GREEN),
    ("1.17× / 1.05×", "total nodes per episode\n(more replans)", ORANGE),
    ("47/50 · 23/50", "success, medium · extreme\n(vs RRT 42/50 · 26/50)", PURPLE),
]
for k, (big, label, color) in enumerate(vals):
    x = .75 + k * 3.04
    card(s, x, 5.95, 2.88, .78, CARD)
    text(s, x + .16, 6.03, 2.55, .3, big, 14, color, True, FONT_SB)
    text(s, x + .16, 6.33, 2.6, .38, label.replace("\n", "  "), 8.5, BODY, False, FONT)
add_notes(s, "This slide isolates the hybrid's design goal. Per planning call, the median node count is 0.73 times RRT's "
             "on medium and 0.91 times on extreme. Aggregated over all plans it is essentially parity, 0.97 and 0.99. "
             "But the total per episode is slightly higher, 1.17 and 1.05, because the hybrid replans more often and failed "
             "episodes can generate very large trees. That is the honest accounting. The success column is the trade-off: "
             "47 vs 42 on medium, but 23 vs 26 on extreme. The hybrid is an efficiency method, not yet a reliability method.")

# ---------------------------------------------------------------- 13 trajectory
s = new_slide()
add_title(s, "One extreme seed, two very different routes",
          "Seed 2: both planners succeed; the hybrid flies 11.9 m instead of 23.7 m.")
card(s, .55, 1.35, 6.45, 5.35, CARD2)
img(s, "fig_trajectory.png", 1.4, 1.5, h=4.72)
text(s, .8, 6.3, 5.9, .3, "Top-down view; ground-truth obstacle layout for seed 2.",
     9, MUTED, False, FONT)
card(s, 7.25, 1.35, 5.4, 1.3, CARD, line=ORANGE)
text(s, 7.45, 1.5, 2.0, .3, "RRT", 15, ORANGE, True, FONT_SB)
text(s, 7.45, 1.86, 4.9, .6, "2.10× path ratio  ·  27.9 s  ·  23 replans  ·  2,749 nodes",
     11.5, BODY, False, FONT)
card(s, 7.25, 2.8, 5.4, 1.3, CARD, line=GREEN)
text(s, 7.45, 2.95, 2.4, .3, "HYBRID", 15, GREEN, True, FONT_SB)
text(s, 7.45, 3.31, 4.9, .6, "1.05× path ratio  ·  11.2 s  ·  15 replans  ·  1,435 nodes",
     11.5, BODY, False, FONT)
text(s, 7.45, 3.62, 4.9, .3, "5,613 PPO proposals — the policy biased the tree, it did not fly it.",
     9, MUTED, False, FONT)
card(s, 7.25, 4.25, 5.4, 1.65, RGBColor(0x10, 0x2A, 0x3C))
text(s, 7.45, 4.4, 4.95, .3, "READ THIS AS AN EXAMPLE, NOT A GUARANTEE", 9.5, ORANGE, True, FONT_SB)
text(s, 7.45, 4.75, 4.95, 1.0,
     "RRT's replans accumulate a long detour; the guided tree stays near the goal corridor. Across all 50 extreme seeds, though, the hybrid succeeds 23 times vs RRT's 26.",
     10, BODY, False, FONT, spacing=1.0)
add_notes(s, "This is a concrete illustration, not a statistical claim. On extreme seed 2, both planners reach the goal. "
             "RRT wanders left after a replan, then comes back, flying 23.7 metres in 27.9 seconds. The hybrid flies a "
             "nearly direct 11.9 metres in 11.2 seconds. The picture shows why the tree-efficiency metric improves: the "
             "PPO proposals keep the tree near the goal corridor. But the next sentence is important: over all 50 extreme "
             "seeds the hybrid succeeds 23 times and RRT 26, so this example is illustrative, not representative of success.")

# ---------------------------------------------------------------- 14 training
s = new_slide()
add_title(s, "Training: PPO improved, SAC collapsed",
          "More steps did not mean a better policy.")
card(s, .95, 1.28, 11.45, 4.25, CARD2)
img(s, "fig_training.png", 1.72, 1.38, 10.5)
notes = [
    ("PPO", "2M steps; training success 0.32 → 0.67. Benchmark: 98% medium, 30% extreme.", CYAN),
    ("SAC", "Peak 0.40 at ~120k; 600k endpoint 0.11. Shipped 100k checkpoint: 82% medium, 18% extreme.", ORANGE),
    ("Lesson", "Checkpoint selection mattered as much as total training time.", GREEN),
]
for k, (head, body, color) in enumerate(notes):
    x = .7 + k * 4.03
    card(s, x, 5.68, 3.85, .98, CARD)
    text(s, x + .18, 5.78, 1.1, .3, head, 12, color, True, FONT_SB)
    text(s, x + .18, 6.08, 3.5, .52, body, 9.3, BODY, False, FONT, spacing=1.0)
text(s, 1.0, 6.68, 11.4, .25, "Curves are training-time evaluations, not the 50-seed benchmark.",
     8.5, MUTED, False, FONT)
add_notes(s, "The training story is different for the two RL methods. PPO improved steadily and finished around 0.67 "
             "training success, which translated into 98% on medium. SAC rose quickly to a peak of 0.40 near 120k steps, "
             "then collapsed to about 0.13 by 500k and 0.11 at the 600k endpoint. We screened the saved checkpoints: 100k solves 9/10 medium and 2/10 "
             "extreme, while 150k and later solve at most 5/10 medium and 0/10 extreme. We therefore ship the 100k "
             "checkpoint for SAC and keep the 600k endpoint as a record of the instability. This is why the SAC row in the "
             "benchmark says 100k checkpoint. The lesson is that total steps are not a quality guarantee.")

# ---------------------------------------------------------------- 15 challenges
s = new_slide()
add_title(s, "Challenges — and how we tackled them",
          "Three midterm problems solved; perception remains the hard one.")
ch = [
    ("01", "Repeatable worlds",
     "Seeded procedural layouts; the same 50 seeds for every method; deterministic replay matched the saved CSVs."),
    ("02", "Fair comparison",
     "Same physics, sensor, PID, limits, failure rules and evaluation seeds: 500 controlled flights."),
    ("03", "Dynamic replanning",
     "Planners replan at 8 Hz in simulation; only validated paths are flown; no compute stalls appeared."),
    ("04", "Perception & RL stability",
     "The 3 m lidar misses narrow boxes; SAC regressed after 120k; PPO is used only as a sampling prior."),
]
for k, (num, head, body) in enumerate(ch):
    y = 1.32 + k * 1.22
    card(s, .7, y, 3.95, 1.06, CARD2)
    pill(s, .88, y + .34, .42, .34, num, CYAN, NAVY, 9.5)
    text(s, 1.44, y + .27, 3.05, .55, head, 13, WHITE, True, FONT_SB, spacing=.95)
    card(s, 4.8, y, 7.85, 1.06, CARD)
    text(s, 5.02, y + .17, 7.4, .76, body, 11.5, BODY, False, FONT, spacing=1.0)
card(s, .7, 6.3, 11.95, .5, RGBColor(0x10, 0x2A, 0x3C))
rich(s, .98, 6.41, 11.4, .3,
     [("The bottleneck moved from planning speed to perception.", CYAN, True)],
     12)
add_notes(s, "These were the midterm's three challenges plus the one that emerged during the work. Repeatability and fair "
             "comparison are solved by seeding and by holding the simulator fixed. Replanning latency was not a problem at "
             "8 Hz in simulation; the planners are fast enough, and we only fly validated paths. The remaining challenge is "
             "perception. A 24-ray, 3-metre sensor gives a very local and sparse view, so the map can be wrong at exactly "
             "the moment a planner commits to a gap. That is also why the reactive policies struggle in extreme clutter.")

# ---------------------------------------------------------------- 16 lines of effort
s = new_slide()
add_title(s, "Midterm lines of effort: status",
          "Four complete, one partial.")
efforts = [
    ("01", "Simulated environments", "Five densities, seeded layouts, identical physics and sensing.", "DONE", GREEN),
    ("02", "Reward design", "Progress, time, crash, success, clearance and smoothness terms.", "DONE", GREEN),
    ("03", "More training", "PPO 2M steps; SAC 600k steps; checkpoint screening.", "DONE", GREEN),
    ("04", "Larger samples", "50 seeds per method and density = 500 benchmark flights.", "DONE", GREEN),
    ("05", "Wind and hazards", "Randomized wind in RL training; benchmark remains wind-free.", "PARTIAL", ORANGE),
]
for k, (num, head, body, status, color) in enumerate(efforts):
    y = 1.3 + k * 1.0
    card(s, .7, y, 11.95, .88, CARD if k % 2 == 0 else CARD2)
    pill(s, .9, y + .27, .42, .32, num, CYAN, NAVY, 9.5)
    text(s, 1.45, y + .24, 3.2, .35, head, 12.5, WHITE, True, FONT_SB)
    text(s, 4.65, y + .24, 6.4, .4, body, 10.8, BODY, False, FONT)
    pill(s, 10.55, y + .22, 1.75, .4, status, color, NAVY, 9.5)
card(s, .7, 6.33, 11.95, .47, RGBColor(0x10, 0x2A, 0x3C))
rich(s, .98, 6.43, 11.4, .3,
     [("The remaining wind item is a robustness study, not a missing implementation.", CYAN, True)],
     11.5)
add_notes(s, "This is a direct status check against the midterm's five lines of effort. The simulator, reward design, extra "
             "training and larger sample are complete. Wind is partial: it was used during RL training, but the final "
             "benchmark is deliberately wind-free so that the planner and policy comparison stays controlled. Adding wind to "
             "the benchmark is a separate robustness experiment, not something we hid. The larger sample is 500 flights, "
             "which is the main reason the final numbers are more trustworthy than the midterm's 20-trial chart.")

# ---------------------------------------------------------------- 17 conclusions + future
s = new_slide()
add_title(s, "Conclusions and future work",
          "What held up, what failed, and where to go next.")
card(s, .7, 1.33, 5.9, 4.55, CARD)
text(s, .95, 1.52, 5.3, .35, "CONCLUSIONS", 11, CYAN, True, FONT_SB)
bullets(s, .95, 1.95, 5.35, 3.75, [
    [("A* is the overall benchmark. ", CYAN, True), ("98% medium, 54% extreme, shortest paths.", BODY, False)],
    [("PPO is the best learned policy on medium. ", PURPLE, True), ("98%, but only 30% on extreme.", BODY, False)],
    [("SAC was unreliable here. ", CORAL, True), ("Best checkpoint 82%/18%; the 600k endpoint collapsed.", BODY, False)],
    [("The hybrid delivered efficiency, not reliability. ", GREEN, True),
     ("0.73×/0.91× nodes per plan; 14/17 shorter extreme routes; 46% success vs RRT's 52%.", BODY, False)],
], 11.2, space=9)
text(s, .95, 4.92, 5.3, .25, "NET TAKEAWAY", 9, MUTED, True, FONT_SB)
text(s, .95, 5.18, 5.35, .55,
     "Classical planning is still the reliability reference; learned priors improve efficiency, not safety.",
     10.5, WHITE, False, FONT, spacing=1.0)
card(s, 6.82, 1.33, 5.8, 4.55, CARD2)
text(s, 7.07, 1.52, 5.2, .35, "FUTURE WORK", 11, ORANGE, True, FONT_SB)
bullets(s, 7.07, 1.95, 5.25, 3.75, [
    [("Richer perception: ", ORANGE, True), ("wider field of view, memory or belief maps, sensor fusion.", BODY, False)],
    [("Safer hybrid: ", ORANGE, True), ("A* fallback, confidence gating, risk-aware sampling.", BODY, False)],
    [("Harder worlds: ", ORANGE, True), ("3D flight, moving obstacles, wind as a benchmark axis.", BODY, False)],
    [("Deployment: ", ORANGE, True), ("onboard latency, power, and real-flight validation.", BODY, False)],
], 11.2, bullet_color=ORANGE, space=9)
text(s, 7.07, 4.92, 5.3, .25, "FIRST NEXT STEP", 9, MUTED, True, FONT_SB)
text(s, 7.07, 5.18, 5.3, .55,
     "Add forward-arc sensing and belief decay, then rerun the extreme benchmark.",
     10.5, WHITE, False, FONT, spacing=1.0)
card(s, .7, 6.12, 11.95, .7, RGBColor(0x10, 0x2A, 0x3C))
rich(s, .98, 6.28, 11.4, .4,
     [("No method reached the midterm's 0% collision target in extreme clutter. ", WHITE, True),
      ("Perception is the next problem to solve.", CYAN, True)],
     11.5)
add_notes(s, "The conclusions are deliberately mixed. A* is still the method to beat, and PPO is the one learned policy that "
             "matches it on medium. SAC was not reliable, and we show that rather than hiding it. The hybrid achieved the "
             "goal we set at midterm on the planning side: fewer nodes per plan and shorter extreme routes on shared "
             "successes. It did not beat RRT on extreme success. The 0% collision target from the midterm was not achieved "
             "in extreme clutter; every method still collides. The future work therefore starts with perception, then safer "
             "hybrid arbitration, then harder worlds and real flight.")

# ---------------------------------------------------------------- 18 references + questions
s = new_slide()
add_title(s, "References & resources", None)
card(s, .7, 1.25, 8.35, 5.3, CARD2)
text(s, .96, 1.44, 7.7, .3, "PAPERS", 10, CYAN, True, FONT_SB)
refs = [
    'Hao, Wenjian, et al. "Cell A* for Navigation of Unmanned Aerial Vehicles in Partially-Known Environments." arXiv, 2020, arxiv.org/abs/2009.07404.',
    'Ikli, Sana, and Ilhem Quenel. "Autonomous Drone Takeoff and Navigation Using Reinforcement Learning." ICAART 2024, pp. 63–71.',
    'Kothari, Mangal, et al. "A Suboptimal Path Planning Algorithm Using Rapidly Exploring Random Trees." Int. J. Aerospace Innovations, 2(1–2), 2010, pp. 93–104.',
    'You, Xi, and Wenjun Yi. "Multimodal History-Window Gated-Attention Soft Actor–Critic for Urban Low-Altitude UAV Navigation." Drones, 10(8), 2026, 605.',
]
yy = 1.82
for ref in refs:
    text(s, .96, yy, 7.8, .55, "•  " + ref, 8.8, BODY, False, FONT, spacing=.98)
    yy += .76
text(s, .96, 4.78, 7.7, .3, "RESOURCES", 10, CYAN, True, FONT_SB)
resources = [
    "Simulator: gym-pybullet-drones (Panerati et al., 2021). github.com/utiasDSL/gym-pybullet-drones.",
    "Libraries: NumPy, PyBullet, Gymnasium, Stable-Baselines3. Code and 50-seed CSVs in the project repository.",
]
yy = 5.08
for res in resources:
    text(s, .96, yy, 7.8, .45, "•  " + res, 8.8, BODY, False, FONT, spacing=.98)
    yy += .48
text(s, .96, 6.08, 7.7, .3,
     "Full tables, CSVs and reproduction commands: RESULTS.md.",
     8.5, MUTED, False, FONT)
card(s, 9.3, 1.25, 3.3, 5.3, CARD)
text(s, 9.55, 1.55, 2.85, .7, "Thank you.", 28, WHITE, True, FONT_SB)
text(s, 9.55, 2.35, 2.8, .55, "Questions?", 22, CYAN, False, FONT)
text(s, 9.55, 3.2, 2.8, .95,
     "Dennis Morgan\nBrandon Ikwuagwu\nNoah Kim\nKristian Hipolito",
     9.5, BODY, False, FONT, spacing=1.12)
text(s, 9.55, 4.55, 2.8, .6, "CS 3793\nFinal Presentation · November 2026",
     8.5, ORANGE, True, FONT, spacing=1.15)
text(s, 9.55, 5.4, 2.8, .9,
     "Code: drone_astar.py · drone_rrt.py · drone_ppo.py · drone_sac.py · drone_hybr.py",
     7.8, MUTED, False, FONT, spacing=1.05)
add_notes(s, "The papers are the core references from the midterm. The resources section lists the simulator, the Python "
             "libraries, and the five standalone scripts. The result CSVs and the full report are in the project directory. "
             "Thank you — I am happy to take questions.")

out = os.path.join(BASE, "FinalPresentation.pptx")
prs.save(out)
print("saved", out, "slides", len(prs.slides))
