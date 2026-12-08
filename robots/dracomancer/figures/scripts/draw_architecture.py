#!/usr/bin/env python3
"""Draw the teleoperation thesis diagrams as standalone vector images."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

from matplotlib import pyplot as plt
from matplotlib.font_manager import FontProperties, findfont
from matplotlib.patches import Circle, Ellipse, FancyArrowPatch, FancyBboxPatch, Polygon, Rectangle
from matplotlib.path import Path as PlotPath


WIDTH = 156  # mm at thesis size
FONT = "Times New Roman"

# Line icons use the same geometry in every figure. Coordinates are in mm.
ICON_LINES = {
    "operator": (((-3, 3), (-2.5, 1.5), (-1.2, 0.7), (1.2, 0.7), (2.5, 1.5), (3, 3)),),
    "device": (((-3, -2.2), (-0.9, -0.2), (-2.7, 2.4)), ((3, -2.2), (0.9, -0.2), (2.7, 2.4))),
    "robot": (((-4.5, 0.7), (-1.5, -1.8), (1.5, 1.8), (4.5, -0.7)),
              ((-3.2, -2.6), (0.2, -2.6)), ((-0.2, 2.6), (3.2, 2.6))),
    "arm": (((-2.8, 2.3), (-0.8, -1.9), (3, -0.2)), ((-4, 3), (-1.5, 3))),
    "joystick": (((0, -1.4), (0, 1.4)), ((-2.9, 1.4), (2.9, 1.4), (3.5, 3), (-3.5, 3), (-2.9, 1.4))),
    "chip": (((-2.4, -2.4), (2.4, -2.4), (2.4, 2.4), (-2.4, 2.4), (-2.4, -2.4)),
             ((-3.8, -1.2), (-2.4, -1.2)), ((-3.8, 1.2), (-2.4, 1.2)),
             ((2.4, -1.2), (3.8, -1.2)), ((2.4, 1.2), (3.8, 1.2)),
             ((-1.2, -3.8), (-1.2, -2.4)), ((1.2, -3.8), (1.2, -2.4)),
             ((-1.2, 2.4), (-1.2, 3.8)), ((1.2, 2.4), (1.2, 3.8))),
    "pc": (((-4, -2.65), (4, -2.65), (4, 2.65), (-4, 2.65), (-4, -2.65)),
           ((-2.5, 0.8), (-0.8, 0.8), (-0.8, -0.9), (-2.5, -0.9), (-2.5, 0.8)),
           ((1.5, -1.1), (4, -1.1)), ((1.5, 1.1), (4, 1.1))),
}
ICON_CIRCLES = {
    "operator": ((0, -1.95, 1.35),),
    "device": ((-0.9, -0.2, 0.6), (0.9, -0.2, 0.6)),
    "robot": ((-4.5, 0.7, 0.6), (-1.5, -1.8, 0.65), (1.5, 1.8, 0.65), (4.5, -0.7, 0.6)),
    "arm": ((-0.8, -1.9, 0.7),),
    "joystick": ((0, -2.5, 1.1),),
}


class Diagram:
    """Use millimetres from the upper-left corner for the figure layout."""

    def __init__(self, height):
        self.figure = plt.figure(figsize=(WIDTH / 25.4, height / 25.4))
        self.axes = self.figure.add_axes([0, 0, 1, 1], xlim=(0, WIDTH), ylim=(height, 0))
        self.axes.set_axis_off()

    def label(self, x, y, text, *, size=9, bold=False, align="center"):
        self.axes.text(x, y, text, fontsize=size, color="black", ha=align, va="center",
                       fontweight="bold" if bold else "normal", linespacing=1.15, zorder=4)

    def frame(self, x, y, width, height, *, kind="process", dashed=False, line_width=0.8):
        style = dict(linewidth=line_width, edgecolor="black", facecolor="white",
                     linestyle="--" if dashed else "-")
        if kind == "hardware":
            patch = FancyBboxPatch((x, y), width, height, boxstyle="round,pad=0,rounding_size=2", **style)
        elif kind == "signal":
            slant = 2.6
            patch = Polygon(((x + slant, y), (x + width, y), (x + width - slant, y + height),
                             (x, y + height)), **style)
        elif kind == "decision":
            patch = Polygon(((x + width / 2, y), (x + width, y + height / 2),
                             (x + width / 2, y + height), (x, y + height / 2)), **style)
        elif kind == "actor":
            patch = Ellipse((x + width / 2, y + height / 2), width, height, **style)
        else:
            patch = Rectangle((x, y), width, height, **style)
        self.axes.add_patch(patch)

    def icon(self, name, x, y, *, scale=1):
        for line in ICON_LINES[name]:
            vertices = [(x + scale * px, y + scale * py) for px, py in line]
            xs, ys = zip(*vertices)
            self.axes.plot(xs, ys, color="black", linewidth=0.85, solid_capstyle="round",
                           solid_joinstyle="round", zorder=4)
        for px, py, radius in ICON_CIRCLES.get(name, ()):
            self.axes.add_patch(Circle((x + scale * px, y + scale * py), scale * radius,
                                       edgecolor="black", facecolor="white", linewidth=0.85, zorder=5))

    def block(self, x, y, width, height, title, *, detail="", kind="process", dashed=False,
              icon=None, inline_icon=False):
        self.frame(x, y, width, height, kind=kind, dashed=dashed)
        center_x, center_y = x + width / 2, y + height / 2
        if inline_icon:
            self.icon(icon, x + 6, center_y, scale=0.8)
            self.label(x + 11, center_y, title, size=10, bold=True, align="left")
        elif icon:
            self.icon(icon, center_x, center_y - 3)
            self.label(center_x, center_y + 4.5, title, size=10, bold=True)
        else:
            self.label(center_x, center_y - (2.4 if detail else 0), title, size=10, bold=True)
            if detail:
                self.label(center_x, center_y + 2.6, detail, size=8.5)

    def flow(self, *points, dashed=False, both=False):
        self.axes.add_patch(FancyArrowPatch(
            path=PlotPath(points), arrowstyle="<|-|>" if both else "-|>",
            mutation_scale=8, linewidth=1.05, linestyle="--" if dashed else "-",
            color="black", joinstyle="round", zorder=3,
        ))

    def save(self, path):
        self.figure.savefig(path, metadata={"Date": None})
        plt.close(self.figure)


def overview():
    fig = Diagram(52)
    fig.block(2, 3, 28, 23, "Operator", kind="actor", icon="operator")
    fig.block(39, 3, 32, 23, "Device", kind="hardware", icon="device")
    fig.block(80, 3, 36, 23, "Teleoperation\nControl")
    fig.block(125, 3, 29, 23, "Robot", kind="hardware", icon="robot")
    fig.flow((29.6, 12), (39, 12))
    fig.flow((39, 19), (28.9, 19), dashed=True)
    for start in (71, 116):
        fig.flow((start, 14.5), (start + 9, 14.5))

    fig.flow((98, 26), (98, 36), (55, 36), (55, 26), dashed=True)
    fig.label(76.5, 32, "Optional haptic feedback")
    fig.flow((139.5, 26), (139.5, 48), (16, 48), (16, 26))
    fig.label(77, 44, "Visual feedback")
    return fig


def hardware():
    fig = Diagram(65)
    fig.block(2, 4, 36, 12, "Right Arm", kind="hardware", icon="arm", inline_icon=True)
    fig.block(2, 19, 36, 12, "Right Joystick", kind="hardware", icon="joystick", inline_icon=True)
    fig.block(2, 35, 36, 12, "Left Arm", kind="hardware", icon="arm", inline_icon=True)
    fig.block(2, 50, 36, 12, "Left Joystick", kind="hardware", icon="joystick", inline_icon=True)

    fig.block(66, 4, 30, 58, "Microcontroller", kind="hardware", icon="chip")
    for y, bus, bidirectional in ((10, "RS-485", True), (25, "I²C", False),
                                 (41, "RS-485", True), (56, "I²C", False)):
        fig.flow((38, y), (66, y), both=bidirectional)
        fig.label(52, y - 3, bus, size=8.5)

    fig.block(124, 4, 30, 58, "Onboard PC", kind="hardware", icon="pc")
    fig.flow((96, 22), (124, 22))
    fig.label(110, 18.5, "Measurements", size=8.5)
    fig.label(110, 33, "Serial link", size=8.5)
    fig.flow((124, 44), (96, 44))
    fig.label(110, 47.5, "Current commands", size=8.5)
    return fig


def forward():
    fig = Diagram(85)
    fig.label(2, 4, "Operator Inputs", bold=True, align="left")
    fig.label(79.5, 4, "Command Generation", bold=True)
    fig.label(140.5, 4, "Robot Commands", bold=True)

    # The diagnostics are published by shape control after gating, with measured state.
    fig.frame(39, 9, 81, 29, line_width=0.5)
    fig.label(79.5, 13.5, "Shape Control", bold=True)
    fig.block(2, 18, 31, 15, "Arm Joint Angles", kind="signal")
    fig.block(42, 18, 33, 15, "Shape Retargeting")
    fig.block(83, 18, 34, 15, "Feasibility Gate")
    fig.block(127, 18, 27, 15, "Joint Angles", kind="signal")
    fig.flow((31.7, 25.5), (42, 25.5))
    fig.flow((75, 25.5), (83, 25.5))
    fig.flow((117, 25.5), (128.3, 25.5))

    fig.block(2, 48, 31, 14, "Right Joystick", kind="signal")
    fig.block(39, 48, 81, 14, "Position Control", detail="Midpoint compensation")
    fig.block(127, 48, 27, 14, "Position", kind="signal")
    fig.flow((31.7, 55), (39, 55))
    fig.flow((120, 55), (128.3, 55))
    fig.flow((99, 38), (99, 48))
    fig.label(96, 43, "Joint command and measured state", size=8.5, align="right")

    fig.block(2, 68, 31, 14, "Joystick Inputs", detail="Left tilt, L/R buttons", kind="signal")
    fig.block(39, 68, 81, 14, "Attitude Control")
    fig.block(127, 68, 27, 14, "Attitude", kind="signal")
    fig.flow((31.7, 75), (39, 75))
    fig.flow((120, 75), (128.3, 75))
    return fig


def haptics():
    fig = Diagram(72)
    fig.block(2, 3, 38, 15, "Shape State", kind="signal")
    fig.block(2, 24, 38, 15, "Contact Wrench", kind="signal", dashed=True)
    fig.block(50, 3, 48, 15, "Constraint Feedback")
    fig.block(50, 24, 48, 15, "Contact Feedback", dashed=True)
    fig.block(108, 3, 46, 36, "Sum and Limit Torque")
    fig.flow((38.7, 10.5), (50, 10.5))
    fig.flow((98, 10.5), (108, 10.5))
    fig.flow((44, 10.5), (44, 27), (50, 27), dashed=True)
    fig.flow((38.7, 31.5), (50, 31.5), dashed=True)
    fig.flow((98, 31.5), (108, 31.5), dashed=True)

    fig.block(108, 47, 46, 16, "Device Driver")
    fig.block(50, 47, 48, 16, "Joint Actuators", kind="hardware", icon="arm", inline_icon=True)
    fig.block(5, 44, 30, 22, "Operator", kind="actor", icon="operator")
    fig.flow((131, 39), (131, 47))
    fig.flow((108, 55), (98, 55))
    fig.flow((50, 55), (35, 55))
    fig.label(42.5, 51.5, "Torque", size=8.5)
    fig.label(2, 69.5, "The dashed contact path is disabled by default.", size=8.5, align="left")
    return fig


def configure_fonts():
    for weight in ("normal", "bold"):
        findfont(FontProperties(family=FONT, weight=weight), fallback_to_default=False)
    # Outline the glyphs so the exported figures retain their typography on other systems.
    matplotlib.rcParams.update({"font.family": FONT, "svg.fonttype": "path",
                                "svg.hashsalt": "teleoperation-architecture"})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="directory for the SVG figures")
    args = parser.parse_args()
    configure_fonts()
    args.output.mkdir(parents=True, exist_ok=True)
    for name, draw in (("overview", overview), ("hardware", hardware),
                       ("forward", forward), ("haptics", haptics)):
        draw().save(args.output / f"{name}.svg")


if __name__ == "__main__":
    main()
