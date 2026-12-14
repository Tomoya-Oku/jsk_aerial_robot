#!/usr/bin/env python3
"""Animate a human model and Dracomancer using the same signed device angles."""

import argparse
import csv
import math
from pathlib import Path
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFont
import vtk
from vtk.util.numpy_support import vtk_to_numpy
import yaml

from retarget import shape
from shape_video import RobotActors, link_poses


ROBOT = Path(__file__).resolve().parents[2]
WIDTH, HEIGHT, FPS = 1600, 900, 16
FRAMES = 64
X, Y, Z = np.eye(3)
BACKGROUND = '#0d1723'
PANEL = (0.08, 0.14, 0.20)
WHITE, MUTED, CYAN = '#f3f7fb', '#a9bdcf', '#76d9ec'
SKIN, TEAL, GRAY = (0.75, 0.64, 0.49), (0.36, 0.81, 0.84), (0.36, 0.45, 0.55)
CYAN_COLOR = (.38, .83, .86)
GROUP_START = (0, 0, 0, 1, 3, 4, 4)
ORDER = (0, 1, 2, 3, 4, 6, 5)  # Show physical servo order; calibration uses anatomical order.
LABELS = (
    ('Shoulder abduction', 'Raise the upper arm out to the side.'),
    ('Shoulder flexion', 'Raise the upper arm forward.'),
    ('Shoulder internal rotation', 'Turn the upper arm so the forearm moves toward the torso.'),
    ('Elbow flexion', 'Bend the elbow to bring the forearm toward the upper arm.'),
    ('Forearm pronation', 'Rotate the forearm to turn the palm down.'),
    ('Wrist palmar flexion', 'Bend the wrist toward the palm side.'),
    ('Wrist ulnar deviation', 'Bend the hand toward the little finger.'),
)
AMPLITUDE = (32, 35, 30, 44, 42, 25, 22)


def rotate(axis, angle):
    x, y, z = axis
    cross = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + np.sin(angle) * cross + (1. - np.cos(angle)) * (cross @ cross)


def unit(vector):
    return vector / np.linalg.norm(vector)


def human_motion(side, angles):
    """Human model in a trunk frame with +X right, +Y anterior, and +Z up.

    With the elbow bent forward and the forearm in handshake position, the
    thumb points up and the palm faces inward. That reference fixes the signs
    independently of the robot's URDF or its calibration.
    """
    abd, flex, internal, elbow, pronation, palmar, ulnar = angles
    shoulder = np.array([side * .178, 0., .12])
    abduction_axis = -side * Y
    abduction = rotate(abduction_axis, abd)
    swing = abduction @ rotate(X, flex)
    upper = swing @ rotate(side * Z, internal)
    elbow_center = shoulder - .284 * (upper @ Z)
    bent = upper @ rotate(X, elbow)
    forearm = bent @ rotate(side * Z, pronation)
    wrist = elbow_center - .247 * (forearm @ Z)
    deviation = forearm @ rotate(-X, ulnar)
    palm = deviation @ rotate(side * Y, palmar)
    axes = (abduction_axis, abduction @ X, swing @ (side * Z), upper @ X,
            bent @ (side * Z), deviation @ (side * Y), forearm @ -X)
    centers = (shoulder, shoulder, shoulder, elbow_center, elbow_center, wrist, wrist)
    return shoulder, elbow_center, wrist, palm, axes, centers


def renderer(window, bounds):
    view = vtk.vtkRenderer()
    view.SetViewport(*bounds)
    view.SetBackground(*PANEL)
    view.SetBackground2(.13, .22, .28)
    view.GradientBackgroundOn()
    view.GetActiveCamera().ParallelProjectionOn()
    window.AddRenderer(view)
    return view


def actor(view, source, color):
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(source.GetOutputPort())
    item = vtk.vtkActor()
    item.SetMapper(mapper)
    item.GetProperty().SetColor(*color)
    item.GetProperty().SetSpecular(.16)
    view.AddActor(item)
    return item


def pose_actor(item, center, rotation, scale):
    transform = np.eye(4)
    transform[:3, :3] = rotation @ np.diag(scale)
    transform[:3, 3] = center
    matrix = vtk.vtkMatrix4x4()
    matrix.DeepCopy(transform.ravel())
    item.SetUserMatrix(matrix)


class HumanActors:
    """A geometric mannequin with a thumb and separate fingers for wrist motion."""

    def __init__(self, view):
        sphere = vtk.vtkSphereSource()
        sphere.SetRadius(1.)
        sphere.SetPhiResolution(28)
        sphere.SetThetaResolution(32)
        torso = actor(view, sphere, (.25, .38, .49))
        pose_actor(torso, [0., 0., -.012], np.eye(3), [.183, .100, .24])
        for center, scale in [([0., .006, .218], [.050, .050, .080]),
                              ([0., .012, .307], [.081, .075, .109])]:
            portion = actor(view, sphere, SKIN)
            pose_actor(portion, center, np.eye(3), scale)
        self.arms = {side: [actor(view, sphere, SKIN) for _ in range(11)] for side in (1, -1)}

    @staticmethod
    def segment(item, start, end, radii):
        segment = end - start
        longitudinal = unit(segment)
        transverse = np.cross(longitudinal, X if abs(longitudinal @ X) < .85 else Y)
        transverse = unit(transverse)
        rotation = np.column_stack((transverse, np.cross(longitudinal, transverse), longitudinal))
        pose_actor(item, (start + end) / 2., rotation, [*radii, np.linalg.norm(segment) / 2. + .012])

    def update(self, active_side, motion, values):
        return self.update_arms({active_side: values}, active_side, motion)

    def update_arms(self, angles, active_side=None, motion=0):
        """Pose both arms, optionally highlighting a single calibration motion."""
        active = None
        for side, pieces in self.arms.items():
            shoulder, elbow, wrist, palm, axes, centers = human_motion(side, angles.get(side, np.zeros(7)))
            for index, item in enumerate(pieces):
                color = CYAN_COLOR if side == active_side and index >= GROUP_START[motion] else SKIN
                if active_side is not None and side != active_side:
                    color = tuple(.60 * s + .40 * g for s, g in zip(color, GRAY))
                item.GetProperty().SetColor(*color)
            self.segment(pieces[0], shoulder, elbow, (.052, .050))
            self.segment(pieces[1], elbow, wrist, (.041, .035))
            pose_actor(pieces[2], elbow, np.eye(3), [.044, .042, .043])
            pose_actor(pieces[3], wrist, palm, [.025, .033, .025])
            pose_actor(pieces[4], wrist + palm @ np.array([0., -.006, -.050]), palm, [.019, .043, .056])
            for number, (spacing, length) in enumerate([(.034, .054), (.013, .067), (-.007, .063), (-.028, .049)]):
                start = wrist + palm @ np.array([0., spacing, -.086])
                end = start + palm @ np.array([-side * .010, spacing * .15, -length])
                self.segment(pieces[5 + number], start, end, (.0085, .009))
            start = wrist + palm @ np.array([0., .019, -.031])
            end = wrist + palm @ np.array([-side * .018, .068, -.071])
            self.segment(pieces[9], start, end, (.013, .012))
            # Contrast stripe makes the hand surface readable during axial rotation.
            pose_actor(pieces[10], wrist + palm @ np.array([side * .017, -.003, -.070]), palm, [.006, .033, .009])
            pieces[10].GetProperty().SetColor(.10, .31, .37)
            if side == active_side:
                active = centers[motion], axes[motion]
        return active


class AxisIndicator:
    def __init__(self, view):
        arrow = vtk.vtkArrowSource()
        arrow.SetTipRadius(.055)
        arrow.SetShaftRadius(.015)
        arrow.SetTipLength(.18)
        arrow.SetTipResolution(24)
        arrow.SetShaftResolution(24)
        self.arrow = actor(view, arrow, (1., .73, .34))
        pivot = vtk.vtkSphereSource()
        pivot.SetRadius(1.)
        self.pivot = actor(view, pivot, (1., .73, .34))
        for item in (self.arrow, self.pivot):
            item.GetProperty().LightingOff()

    def update(self, center, axis):
        perpendicular = unit(np.cross(axis, X if abs(axis @ X) < .85 else Y))
        rotation = np.column_stack((axis, perpendicular, np.cross(axis, perpendicular)))
        pose_actor(self.arrow, center - .10 * axis, rotation, [.260, .260, .260])
        pose_actor(self.pivot, center, np.eye(3), [.019, .019, .019])


def robot_scene(view, model, color_of=None):
    robot = RobotActors(view, model, color_of or (lambda *_: GRAY))
    # Simplify the drawing meshes once so all 14 clips can render interactively.
    simplified = {}
    for _, _, item in robot.items:
        mapper = item.GetMapper()
        reader = mapper.GetInputConnection(0, 0).GetProducer()
        if not isinstance(reader, vtk.vtkSTLReader):
            continue
        name = reader.GetFileName()
        if name not in simplified:
            reduction = vtk.vtkQuadricDecimation()
            reduction.SetInputConnection(reader.GetOutputPort())
            reduction.SetTargetReduction(.87)
            reduction.Update()
            simplified[name] = reduction
        mapper.SetInputConnection(simplified[name].GetOutputPort())
    return robot


def style_robot(robot, side, servo):
    for name, _, item in robot.items:
        active_side = name.startswith(f'{side}_link')
        downstream = active_side and int(name[len(side) + 5]) >= servo
        color = TEAL if downstream else ((.52, .62, .70) if active_side else GRAY)
        item.GetProperty().SetColor(*color)
        item.GetProperty().SetOpacity(1. if name == 'base_link' or active_side else .43)


def robot_axis(model, poses, name, sign):
    joint = model.joints[name]
    frame = poses[joint['parent']] @ joint['origin']
    return frame[:3, 3], sign * (frame[:3, :3] @ joint['axis'])


def reference(motion, side, config):
    human_angles = np.zeros(7)
    robot_angles = {}
    # Raise the forearm for rotation and wrist demonstrations so their motion is visible.
    if motion in (2, 4, 5, 6):
        human_angles[3] = math.radians(85.)
    if human_angles[3]:
        robot_angles[config['names'][3]] = human_angles[3] / config['scale'][3]
    return human_angles, robot_angles


def camera(view, side, motion, pivot, shoulder):
    if motion >= 4:
        focus = .67 * pivot + .33 * shoulder + np.array([0., .055, -.070])
        delta, scale = np.array([side * 1.24, 2.5, 1.53]), .39
    elif motion in (1, 3):
        focus = shoulder + np.array([-side * .05, .08, -.185])
        delta, scale = np.array([side * 2.9, 1.23, .63]), .56
    elif motion == 2:
        focus = shoulder + np.array([-side * .06, .09, -.15])
        delta, scale = np.array([side * .87, 2.6, 1.30]), .49
    else:
        focus = shoulder + np.array([side * .01, .0, -.19])
        delta, scale = np.array([side * .30, 2.7, .45]), .56
    cam = view.GetActiveCamera()
    cam.SetParallelScale(scale)
    cam.SetFocalPoint(*focus)
    cam.SetPosition(*(focus + delta))
    cam.SetViewUp(*Z)
    view.ResetCameraClippingRange()


def angle_for_frame(frame, amplitude):
    # Hold the reference, ease outward, hold the endpoint, ease back, hold.
    outward, back = 9, 42
    progress = np.clip((frame - outward) / 19, 0., 1.)
    retreat = np.clip((frame - back) / 16, 0., 1.)
    return amplitude * (.5 * (np.cos(np.pi * retreat) - np.cos(np.pi * progress)))


def fonts():
    font_dir = Path('/usr/share/fonts/truetype/dejavu')
    return {size: ImageFont.truetype(str(font_dir / ('DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf')), size)
            for size, bold in [(23, False), (25, False), (30, True), (44, True)]}


def overlay(image, typefaces, side, motion, servo_id, value, index):
    draw = ImageDraw.Draw(image)
    draw.rectangle((0, 0, WIDTH, 157), fill=BACKGROUND)
    draw.rectangle((0, 740, WIDTH, HEIGHT), fill=BACKGROUND)
    draw.rectangle((792, 154, 808, 740), fill=BACKGROUND)
    title, description = LABELS[motion]
    title = f'{side.capitalize()} arm  |  {title}'
    draw.text((46, 22), title, fill=WHITE, font=typefaces[44])
    draw.text((48, 89), description, fill=MUTED, font=typefaces[25])
    draw.text((1552, 35), f'{index:02d} / 14', fill=MUTED, font=typefaces[25], anchor='ra')
    for x, label in [(43, 'Human arm'), (835, f'Dracomancer  /  Servo ID {servo_id}')]:
        width = round(draw.textlength(label, font=typefaces[25])) + 28
        draw.rounded_rectangle((x, 172, x + width, 222), radius=9, fill='#132230')
        draw.text((x + 14, 181), label, fill=WHITE, font=typefaces[25])
    draw.text((WIDTH // 2, 768), f'Device joint rotation  {value:+.1f}°',
              fill=CYAN, font=typefaces[30], anchor='ma')
    draw.text((WIDTH // 2, 824), 'Orange arrows indicate positive rotation axes.',
              fill=MUTED, font=typefaces[23], anchor='ma')


def image(window, capture):
    window.Render()
    capture.Modified()
    capture.Update()
    pixels = vtk_to_numpy(capture.GetOutput().GetPointData().GetScalars())
    width, height = window.GetSize()
    return Image.fromarray(np.flipud(pixels.reshape(height, width, 3)).copy())


def load_robot():
    xml = subprocess.check_output(['xacro', str(ROBOT / 'urdf/dracomancer.urdf.xacro')], text=True)
    model = shape.UrdfModel(xml)
    mapping = yaml.safe_load((ROBOT / 'config/control/shape.yaml').read_text())['shape']['joint_mapping']
    return model, mapping


def run(output, preview):
    model, mapping = load_robot()
    window = vtk.vtkRenderWindow()
    window.SetOffScreenRendering(True)
    window.SetMultiSamples(4)
    window.SetSize(WIDTH, HEIGHT)
    human_view = renderer(window, (0., .174, .5, .832))
    robot_view = renderer(window, (.5, .174, 1., .832))
    human, robot = HumanActors(human_view), robot_scene(robot_view, model)
    human_axis, drac_axis = AxisIndicator(human_view), AxisIndicator(robot_view)
    capture = vtk.vtkWindowToImageFilter()
    capture.SetInput(window)
    capture.ReadFrontBufferOff()
    capture.ShouldRerenderOff()
    typefaces = fonts()
    rows = []

    def render_panel(encoder):
        for side, handedness, first_id in [('right', 1, 1), ('left', -1, 11)]:
            zero = mapping[side]
            for motion in ORDER:
                joint = zero['names'][motion]
                sign = zero['scale'][motion]
                servo = int(joint.rsplit('_', 1)[1])
                servo_id = first_id + servo - 1
                h0, r0 = reference(motion, side, zero)
                shoulder, _, _, _, axes, centers = human_motion(handedness, h0)
                poses = link_poses(model, r0)
                pivot, axis = robot_axis(model, poses, joint, sign)
                dot = float(axes[motion] @ unit(axis))
                delta = math.degrees(math.acos(float(np.clip(dot, -1., 1.))))
                start = len(rows) * FRAMES / FPS
                rows.append([side, servo_id, shape.HUMAN_COORDINATES[motion], joint, sign,
                             round(delta, 2), math.degrees(h0[3]), start])
                style_robot(robot, side, servo)
                shoulder_robot, _ = robot_axis(model, poses, f'{side}_joint_2', 1)
                camera(human_view, handedness, motion, centers[motion], shoulder)
                camera(robot_view, handedness, motion, pivot, shoulder_robot)
                human_axis.update(centers[motion], axes[motion])
                drac_axis.update(pivot, axis)
                frames = range(FRAMES) if encoder else (32,)
                for frame in frames:
                    value = angle_for_frame(frame, AMPLITUDE[motion])
                    h, r = h0.copy(), r0.copy()
                    h[motion] += math.radians(value)
                    r[joint] = r.get(joint, 0.) + math.radians(value) / sign
                    human.update(handedness, motion, h)
                    robot.update(r, np.eye(4))
                    canvas = image(window, capture)
                    overlay(canvas, typefaces, side, motion, servo_id, value, len(rows))
                    if encoder:
                        encoder.stdin.write(canvas.tobytes())
                    else:
                        canvas.save(output/f'{servo_id:02}.png')
                print(f'ID {servo_id:2}: {LABELS[motion][0]}  {delta:6.2f} deg', flush=True)

    if preview:
        render_panel(None)
    else:
        command = ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-nostdin', '-n', '-f', 'rawvideo',
                   '-pixel_format', 'rgb24', '-video_size', f'{WIDTH}x{HEIGHT}', '-framerate', str(FPS),
                   '-i', 'pipe:0', '-c:v', 'libx264', '-preset', 'fast', '-crf', '18', '-pix_fmt', 'yuv420p',
                   '-movflags', '+faststart', str(output/'axes.mp4')]
        with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
            render_panel(encoder)
            encoder.stdin.close()
            if encoder.wait() != 0:
                raise RuntimeError('ffmpeg could not encode the video')
    with (output/'axes.csv').open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['side', 'servo_id', 'motion', 'urdf_joint', 'urdf_to_device_sign',
                         'positive_axis_difference_deg', 'baseline_elbow_deg', 'start_s'])
        writer.writerows(rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--preview', action='store_true', help='save one image per joint')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    run(args.output, args.preview)
