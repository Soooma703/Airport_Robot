#!/usr/bin/env python3
"""One slide: the robot model used in the simulation (not the actual design)."""
import os
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_SHAPE, MSO_CONNECTOR
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.util import Inches, Pt

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
rgb = RGBColor.from_string
p = Presentation()
p.slide_width, p.slide_height = Inches(13.333), Inches(7.5)
s = p.slides.add_slide(p.slide_layouts[5])
t = s.shapes.title
t.left, t.top, t.width, t.height = Inches(0.6), Inches(0.4), Inches(12.13), Inches(0.9)
tf = t.text_frame
tf.word_wrap = True
tf.margin_left = tf.margin_right = 0
tf.vertical_anchor = MSO_ANCHOR.MIDDLE
tf.text = "Robot model in the simulation: not the actual design"
tf.paragraphs[0].alignment = PP_ALIGN.LEFT
r = tf.paragraphs[0].runs[0]
r.font.size, r.font.bold, r.font.name, r.font.color.rgb = Pt(34), True, "Arial", rgb("182A38")

X, Y, W, K = 0.6, 1.6, 7.9, 7.9 / 1200
pic = s.shapes.add_picture(os.path.join(ROOT, "docs/images/04_lift_up.png"), Inches(X), Inches(Y))
pic.crop_right, pic.crop_top, pic.crop_bottom = 400 / 1600, 120 / 900, 20 / 900
pic.width, pic.height = Inches(W), Inches(760 * K)
pic._element.nvPicPr.cNvPr.set("descr", "Isaac Sim image of the TriOrb BASE model connected to a yellow lift dolly by a tow bar")


def label(text, cx, cy, w, px, py):
    tx, ty = X + px * K, Y + (py - 120) * K
    c = s.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, Inches(cx), Inches(cy), Inches(tx), Inches(ty))
    c.line.color.rgb, c.line.width = rgb("12394A"), Pt(2)
    b = s.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(cx - w / 2), Inches(cy - 0.19), Inches(w), Inches(0.38))
    b.fill.solid(); b.fill.fore_color.rgb = rgb("12394A"); b.line.fill.background(); b.shadow.inherit = False
    f = b.text_frame; f.margin_top = f.margin_bottom = 0; f.vertical_anchor = MSO_ANCHOR.MIDDLE
    f.text = text; f.paragraphs[0].alignment = PP_ALIGN.CENTER
    q = f.paragraphs[0].runs[0].font; q.size, q.bold, q.name, q.color.rgb = Pt(14), True, "Arial", rgb("FFFFFF")


label("TriOrb BASE", 1.75, 5.7, 1.6, 170, 535)
label("Tow bar", 3.1, 2.85, 1.1, 365, 478)
label("Lift dolly", 5.6, 5.9, 1.3, 760, 620)

box = s.shapes.add_textbox(Inches(8.95), Inches(Y), Inches(3.8), Inches(760 * K))
f = box.text_frame; f.word_wrap = True
f.margin_left = f.margin_right = f.margin_top = f.margin_bottom = 0
f.vertical_anchor = MSO_ANCHOR.MIDDLE
items = [
    ("Why it is different", "We made this model before we received the structural design."),
    ("What we assumed", "The lift dolly has motors, so it moves as one body with TriOrb."),
    ("Next step", "Next week, we will correct the model to match the structural design."),
]
first = True
for h, b in items:
    a = f.paragraphs[0] if first else f.add_paragraph()
    if not first:
        a.space_before = Pt(26)
    first = False
    for para, txt, size, bold, col in ((a, h, 20, True, "087B78"), (f.add_paragraph(), b, 18, False, "191919")):
        u = para.add_run(); u.text = txt
        u.font.size, u.font.bold, u.font.name, u.font.color.rgb = Pt(size), bold, "Arial", rgb(col)
        if not bold:
            para.space_before = Pt(4)
p.save(os.path.join(ROOT, "docs/TriOrb_simulation_robot_model_slide.pptx"))
