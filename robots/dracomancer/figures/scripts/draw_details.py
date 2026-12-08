#!/usr/bin/env python3
"""Draw detailed teleoperation diagrams for the thesis."""

import argparse
from pathlib import Path

import draw_architecture as diagrams


def direct():
    fig = diagrams.Diagram(66)
    fig.label(2, 4, "Single-Arm Mapping", bold=True, align="left")
    fig.label(2, 37, "Bimanual Mapping", bold=True, align="left")
    for y, label, angles, mapping in (
        (10, "Right Arm", "Zero and scale", "Wrist mix → J1\nElbow split → J2\nShoulder → J3"),
        (43, "Both Arms", "Neutral-pose offsets", "Left elbow → J1\nL−R shoulders → J2\nRight elbow → J3"),
    ):
        mid = y + 9.5
        fig.block(2, y, 27, 19, label, kind="signal")
        fig.block(37, y, 35, 19, "Anatomical Angles", detail=angles)
        fig.block(80, y, 39, 19, mapping)
        fig.flow((27.7, mid), (37, mid))
        fig.flow((72, mid), (80, mid))
        fig.flow((119, mid), (127, mid))

    fig.block(127, 10, 27, 52, "Joint Limits", detail="Shape reference")
    return fig


def shape():
    fig = diagrams.Diagram(86)
    for y, source, detail, centerline in ((3, "Device Angles", "", "Device Centerline"),
                                          (24, "Trial Angles", "Solver iterate", "Robot Centerline")):
        mid = y + 7.5
        fig.block(2, y, 31, 15, source, detail=detail, kind="signal")
        fig.block(41, y, 34, 15, centerline, detail="Forward kinematics")
        fig.block(83, y, 31, 15, "Normalize and\nSample")
        fig.flow((31.7, mid), (41, mid))
        fig.flow((75, mid), (83, mid))
        fig.flow((114, mid), (122, mid))

    fig.block(122, 3, 32, 36, "Weighted\nShape Error")
    fig.block(116, 49, 38, 17, "Bounded Solver", detail="Previous and rest poses")
    fig.block(61, 45, 45, 25, "Within\nBudget?", kind="decision")
    fig.block(2, 49, 49, 17, "Shape Reference", kind="signal")
    fig.block(60, 75, 47, 9, "Hold Last Command")
    fig.flow((138, 39), (138, 49))
    fig.flow((116, 57.5), (106, 57.5))
    fig.flow((61, 57.5), (49.7, 57.5))
    fig.flow((83.5, 70), (83.5, 75))
    fig.label(55.5, 53.5, "Yes", size=8.5)
    fig.label(87, 72.5, "No", size=8.5, align="left")
    return fig


def pose():
    fig = diagrams.Diagram(78)
    fig.label(2, 4, "Position", bold=True, align="left")
    fig.block(2, 10, 27, 15, "Right Stick", kind="signal")
    fig.block(37, 10, 36, 15, "Right Gripper Frame", detail="Speed limits")
    fig.block(81, 10, 36, 15, "Midpoint Target", detail="Integrate velocity")
    fig.block(125, 10, 29, 15, "CoG Target", detail="Shape offset", kind="signal")
    fig.flow((27.7, 17.5), (37, 17.5))
    fig.flow((73, 17.5), (81, 17.5))
    fig.flow((117, 17.5), (126.3, 17.5))

    fig.label(2, 35, "Attitude", bold=True, align="left")
    fig.block(2, 41, 27, 15, "Left Stick", kind="signal")
    fig.block(2, 61, 27, 15, "L/R Buttons", kind="signal")
    fig.block(37, 41, 36, 15, "Left Gripper Frame", detail="World roll and pitch")
    fig.block(37, 61, 36, 15, "World Yaw", detail="Opposite directions")
    fig.block(81, 41, 36, 35, "Attitude Update", detail="Rate and angle limits")
    fig.block(125, 51, 29, 15, "Attitude Target", kind="signal")
    fig.flow((27.7, 48.5), (37, 48.5))
    fig.flow((27.7, 68.5), (37, 68.5))
    fig.flow((73, 48.5), (81, 48.5))
    fig.flow((73, 68.5), (81, 68.5))
    fig.flow((117, 58.5), (126.3, 58.5))
    return fig


def feedback():
    fig = diagrams.Diagram(91)
    fig.block(2, 3, 33, 15, "Shape State", kind="signal")
    fig.block(2, 25, 33, 15, "Contact Wrench", kind="signal", dashed=True)
    fig.block(41, 3, 34, 15, "Mapping Jacobian")
    fig.block(41, 25, 34, 15, "Contact Geometry", detail="Frame and Jacobian", dashed=True)
    fig.block(83, 3, 32, 15, "Constraint Torque", detail="Shape error and damping")
    fig.block(83, 25, 32, 15, "Contact Torque", dashed=True)
    fig.block(123, 3, 31, 37, "Sum and Limit", detail="Magnitude and slew rate")
    fig.flow((33.7, 10.5), (41, 10.5))
    fig.flow((33.7, 32.5), (41, 32.5), dashed=True)
    fig.flow((75, 10.5), (83, 10.5))
    fig.flow((75, 32.5), (83, 32.5), dashed=True)
    fig.flow((78, 10.5), (78, 27.5), (83, 27.5), dashed=True)
    fig.flow((115, 10.5), (123, 10.5))
    fig.flow((115, 32.5), (123, 32.5), dashed=True)

    fig.block(111, 47, 43, 29, "Output\nReady?", kind="decision")
    fig.block(62, 54, 39, 15, "Current Conversion")
    fig.block(2, 54, 45, 15, "Joint Actuators", kind="hardware", icon="arm", inline_icon=True)
    fig.block(113, 81, 39, 9, "Torque Off")
    fig.flow((138.5, 40), (138.5, 45), (132.5, 45), (132.5, 47))
    fig.flow((111, 61.5), (101, 61.5))
    fig.flow((62, 61.5), (47, 61.5))
    fig.flow((132.5, 76), (132.5, 81))
    fig.label(106, 57.5, "Yes", size=8.5)
    fig.label(136, 78.5, "No", size=8.5, align="left")
    fig.label(2, 81, "Dashed lines mark optional contact feedback.", size=8.5, align="left")
    return fig


FIGURES = {"direct_map": direct, "shape_map": shape, "pose_control": pose, "haptic_detail": feedback}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="directory for the SVG figures")
    args = parser.parse_args()
    diagrams.configure_fonts()
    args.output.mkdir(parents=True, exist_ok=True)
    for name, draw in FIGURES.items():
        draw().save(args.output / f"{name}.svg")


if __name__ == "__main__":
    main()
