#!/usr/bin/env python3
"""Render one bimanual shape replay with the calibrated axes.mp4 models.

  python3 panel_video.py REPLAY_DIR --segments 12 26
  python3 panel_video.py STATIC_DIR --poses 234 648 400
  python3 panel_video.py PHASE2_DIR --study
  python3 panel_video.py PHASE2_DIR --study --realtime

Show each pose for two seconds. For independent static inputs, interpolate
only for display and report sampling shifts only at the recorded solutions.
Interpolate the recorded 10 Hz joint angles, then recompute both centerlines.
The shape residual is evaluated before projection, in the controller's comparison
frame. Millimetres refer to the full DRAGON centerline length.
"""

import argparse
import csv
from pathlib import Path
import subprocess

import numpy as np
from PIL import ImageDraw, ImageFont
from scipy.ndimage import gaussian_filter1d, maximum_filter1d
from scipy.spatial.transform import Rotation, Slerp
import vtk

import axis_video as axes
from output import figure_dir
import plot_samples as samples
from retarget import shape
import shape_video as replay


WIDTH, HEIGHT, FPS = 2560, 1440, 60
TOP, FOOT, GAP = 96, 1280, 14
HALF = (WIDTH - GAP) // 2
ROW = (FOOT - TOP - GAP) // 2
# Right-front oblique view from the shoulder rotation chapter of axes.mp4.
EYE = axes.unit(np.array([.87, 2.6, 1.30]))
RIGHT = axes.unit(np.cross(axes.Z, EYE))
UP = np.cross(EYE, RIGHT)
SCREEN = np.column_stack((RIGHT, UP))
WHITE, MUTED = axes.WHITE, axes.MUTED
CYAN, AMBER = '#65e1ec', '#ffbb64'
LINE_COLORS = ((.38, .88, .93), (1., .70, .32))


def playback(inputs, commands, segments, rate):
    """Resample in joint space, preserving every recorded settled pose exactly."""
    steps, speeds, held, labels = [], [], [], []
    cuts = np.r_[0, np.flatnonzero(np.diff(segments)) + 1, len(segments)]
    for start, stop in zip(cuts[:-1], cuts[1:]):
        split = next((i for i in range(start + 1, stop) if inputs[i] == inputs[i - 1]), stop)
        if split == stop:
            # No convergence hold. Preserve the original input clock.
            count = round((stop - start) * FPS / rate)
            steps.extend(np.minimum(start + np.arange(count) * rate / FPS, len(inputs) - 1))
            speeds.extend([1.] * count)
            held.extend([False] * count)
            # Interpolation can touch the next sample before its segment starts.
            labels.extend([segments[start]] * count)
            continue
        # Include the previous endpoint in interpolation only, except at clip start.
        for a, b, wait in [(start, split, False), (split, stop, True)]:
            positions = np.linspace(max(0, a - 1), b - 1, FPS + int(a > 0))[-FPS:]
            steps.extend(positions)
            speeds.extend([FPS * (positions[1] - positions[0]) / rate] * FPS)
            held.extend([wait] * FPS)
            labels.extend([segments[start]] * FPS)
    steps = np.array(steps)
    low, high = np.floor(steps).astype(int), np.ceil(steps).astype(int)
    fraction = (steps - low)[:, None]

    def interpolate(q):
        return q[low] + (q[high] - q[low]) * fraction

    names = tuple(inputs[0])
    q = np.array([[row[name] for name in names] for row in inputs])
    device = [dict(zip(names, row)) for row in interpolate(q)]
    return dict(inputs=device, commands=interpolate(commands), segment=np.array(labels),
                held=held, elapsed=steps / rate, speed=speeds)


def flight_windows(path, windows):
    """Select contiguous stretches at the native 40 Hz without time compression."""
    flight = np.genfromtxt(path, delimiter=',', names=True)
    times = np.concatenate([np.arange(round((b - a) * FPS)) / FPS + a for a, b in windows])
    if not len(times) or times.min() < 0 or times.max() > flight['time_s'][-1]:
        raise ValueError('window outside flight recording')
    idx = np.rint(np.interp(times, flight['time_s'], np.arange(len(flight)))).astype(int)
    data = flight[idx]
    keys = [k for k in data.dtype.names if k.startswith('input_') and k != 'input_age_ms']
    inputs = [{k[6:]: row[k] for k in keys} for row in data]
    held = [i >= 4 and inputs[i] == inputs[i - 4] and inputs[i] == inputs[i - 1]
            for i in range(len(inputs))]
    return dict(inputs=inputs, flight=data, held=held, segment=data['segment'].astype(int),
                speed=np.ones(len(inputs)), realtime=True)


def measured_clip(clip, path, indices, commands, dragon, mapper):
    """Match the movie clock to measured states, including the four gimbals."""
    from hover_report import BASE, GIMBALS
    if 'flight' in clip:
        data = clip['flight']
    else:
        flight = np.genfromtxt(path, delimiter=',', names=True)
        first = np.flatnonzero(flight['source_index'] == indices[0])[0]
        # The bag records the end of every four command ticks. Verify the replay
        # before matching intermediate frames to the nearest simulated state.
        ends = first + 3 + 4 * np.arange(len(indices))
        np.testing.assert_equal(flight['source_index'][ends], indices)
        for j, key in enumerate(shape.DRAGON_JOINTS):
            np.testing.assert_allclose(flight['cmd_' + key][ends], commands[indices, j], atol=1e-9)
        data = flight[first + 3 + np.rint(clip['elapsed'] * 40).astype(int)]
    states = np.column_stack([data[k] for k in shape.DRAGON_JOINTS])
    clip['gimbals'] = [{k: row[k] for k in GIMBALS} for row in data]
    world = np.tile(np.eye(4), (len(data), 1, 1))
    world[:, :3, 3] = np.column_stack([data['base_' + k] for k in BASE[:3]])
    world[:, :3, :3] = Rotation.from_quat(np.column_stack([data['base_' + k] for k in BASE[3:]])).as_matrix()
    clip.update(world=world, flight=data, commands=states, elapsed=data['time_s'])
    # Use the unmodified measured positions, even for small servo overshoots
    # beyond command limits. Reconstruct the comparison frame from the URDF.
    curves = []
    for q in states:
        poses = replay.link_poses(dragon.model, dict(zip(shape.DRAGON_JOINTS, q)))
        tail = poses['link4'] @ shape.transform(dragon.tail)
        path = dragon.points(q) @ tail[:3, :3].T + tail[:3, 3] - poses['inter_joint2'][:3, 3]
        path = path @ poses['fc'][:3, :3] @ mapper.dragon_alignment.T
        curves.append(replay.resample(path, mapper.samples) / np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
    return np.array(curves)


def static_clip(path, poses, mapper, config, device, dragon):
    """Display saved N-point fits, in the requested order of 1-based data rows."""
    rows = np.array(poses) - 1
    with np.load(path) as data:
        seeds = data['seed']
        if not len(rows) or rows.min() < 0 or rows.max() >= len(seeds):
            raise ValueError('pose outside static study')
        column = list(data['samples']).index(mapper.samples)
        if not data['ok'][rows, column].all():
            raise ValueError('incomplete static solution')
        names = data['input_names']
        inputs, commands = data['input'][rows], data['q'][rows, column]
        reference, n_ref = data['q_ref'][rows], int(data['reference'])
        length = float(data['length_mm'])
        np.testing.assert_allclose(length, samples.dragon_length_mm(dragon))
        metrics = {k: data[k][rows, column] * length / 100 for k in ('fit', 'shift', 'end')}
        numbers = [np.count_nonzero(seeds[:i + 1] == seeds[i]) for i in rows]
        static = dict(row=rows + 1, seed=seeds[rows], pose=numbers, total=len(seeds), reference=n_ref, **metrics)

    # Keep each saved pose centred in its two-second slot. The intervening
    # second is a joint-space transition, never a simulated flight trajectory.
    frames = np.arange(len(rows) * 2 * FPS)
    phase = (frames - FPS * 1.5) / (2 * FPS)
    left = np.floor(phase).astype(int)
    a, b = np.maximum(left, 0), np.minimum(left + 1, len(rows) - 1)
    progress = np.clip(2 * (phase - left), 0., 1.)
    mix = (.5 - .5 * np.cos(np.pi * progress))[:, None]
    held = (a == b) | (progress == 0) | (progress == 1)
    index = frames // (2 * FPS)

    def interpolate(values):
        result = (1 - mix) * values[a] + mix * values[b]
        result[held] = values[index[held]]
        return result

    # Compare on the original dense quadrature grid, independent of the
    # twenty dots drawn on each centerline. Verify the archived measurements.
    dense = shape.make_mapper(device, dragon, dict(config, samples=n_ref, weights=samples.trapezoid(n_ref)),
                              samples.STARTUP, 'dual_shape', simulation=True)
    inputs = [dict(zip(names, x)) for x in interpolate(inputs)]
    commands = interpolate(commands)
    delta = np.array([dense.human_shape(x) - dense.dragon_shape(q) for x, q in zip(inputs, commands)])
    rms = np.linalg.norm(delta.reshape(len(delta), -1) * dense.sqrt_w, axis=1) * length
    ends = np.linalg.norm(delta[:, [0, -1]], axis=2) * length
    np.testing.assert_allclose(rms[held], static['fit'][index[held]], atol=1e-6)
    residual = np.array([dense.dragon_shape(q) - dense.dragon_shape(r)
                         for q, r in zip(commands[FPS::2 * FPS], reference)])
    np.testing.assert_allclose(np.linalg.norm(residual.reshape(len(rows), -1) * dense.sqrt_w, axis=1) * length,
                               static['shift'], atol=1e-6)
    np.testing.assert_allclose(np.linalg.norm(residual[:, [0, -1]], axis=2).max(1) * length, static['end'], atol=1e-6)
    return dict(inputs=inputs, commands=commands, segment=index + 1, held=held, rms=rms, ends=ends, static=static)


def study_clip(directory, mapper, dragon, realtime=False):
    """Use measured trajectories and native PID peaks, even during accelerated playback."""
    from hover_report import BASE, JOINTS, LIMITS

    with (directory / 'runs.csv').open() as stream:
        runs = list(csv.DictReader(stream))
    if {int(r['N']) for r in runs} != {mapper.samples}:
        raise ValueError('configured N differs from the recorded study')
    segments = np.genfromtxt(directory / 'segments.csv', names=True, delimiter=',')
    shots = []
    for run in runs:
        seed = int(run['seed'])
        with np.load(directory / f'seed{seed}' / 'telemetry.npz') as raw:
            data = dict(raw)
        rows = segments[segments['seed'] == seed]
        ratios = np.column_stack([rows[k] / limit for k, limit in LIMITS.items()])
        typical = np.argmin(np.linalg.norm(ratios - np.median(ratios, axis=0), axis=1))
        choices = [('Typical response', typical), *zip(['Peak horizontal error', 'Peak altitude error',
                   'Peak yaw error'], ratios.argmax(axis=0))]
        # Reserve one slot for the study-wide body tilt peak, the others
        # for the largest observed rotor excursions in their respective runs.
        if rows['max_tilt_deg'].max() == segments['max_tilt_deg'].max():
            choices.append(('Peak body tilt', rows['max_tilt_deg'].argmax()))
        else:
            choices.append(('Peak rotor tilt', rows['min_axis_up'].argmin()))
        t = data['time_s']
        pid = data['pid']
        rotor = data['rotors']
        quat = ['base_' + key for key in BASE[3:]]
        # Fix the camera's horizontal reference to the initial FC heading.
        # This preserves real yaw excursions, tilt and absolute altitude.
        rotation = Rotation.from_quat(np.column_stack([data[k] for k in quat]))
        heading = Rotation.from_euler('z', -rotation[0].as_euler('ZYX')[0])
        orient = Slerp(t, rotation)
        keys = [k for k in data if k.startswith('input_') and k != 'input_age_ms']
        for group, (label, pick) in enumerate(choices):
            seg = int(rows['segment'][pick])
            a, b = np.flatnonzero(data['segment'] == seg)[[0, -1]]
            width = int(run.get('segment_frames', 0))
            split = a + (width * 4 if width else 2 * 40)
            if not np.all(data['state'][a:b+1] == 5):
                raise ValueError('expected HOVER throughout the selected movement')
            stop = t[b+1] if b+1 < len(t) else np.inf
            pt = pid[:, 0] - data['ros_s'][0]
            select = (pt >= t[a]) & (pt < stop)
            # PID and rotor callbacks can follow the last 40 Hz tick of a
            # segment. Keep them in the hold while freezing the operator.
            r = rotor[rotor[:, 2] == seg]
            end = max(t[b], pt[select][-1], r[-1, 0])
            if realtime or width:
                # Use the half-open segment interval. Do not shift any frame
                # to a peak timestamp, even if the peak falls between frames.
                end = stop if np.isfinite(stop) else max(end, t[b] + 1 / 40)
                ts = t[a] + np.arange(round((end - t[a]) * FPS)) / FPS
                speed = np.ones(len(ts))
                held = ts >= t[split] if split <= b else np.zeros(len(ts), dtype=bool)
            else:
                ts = np.r_[np.linspace(t[a], t[split], FPS, endpoint=False), np.linspace(t[split], end, FPS)]
                speed = np.repeat([t[split] - t[a], end - t[split]], FPS)
                held = np.arange(len(ts)) >= FPS
            errors = pid[select, 1:]
            peaks = errors.max(axis=0)
            np.testing.assert_allclose(peaks / list(LIMITS.values()), ratios[pick])
            load = (errors / list(LIMITS.values())).max(axis=1)
            # The summary also samples the featured peak on its compressed clock.
            if group < 4:
                focus = pt[select][np.argmax(errors[:, group-1] if group else load)]
            elif label == 'Peak body tilt':
                focus = t[a + data['tilt_deg'][a:b+1].argmax()]
            else:
                focus = r[np.argmin(r[:, 3:7].min(axis=1)), 0]
            if not (realtime or width):
                ts[np.argmin(abs(ts - focus))] = focus
            pos = np.column_stack([np.interp(ts, t, data['base_' + k]) for k in BASE[:3]])
            columns = dict(time_s=ts, tilt_deg=np.interp(ts, t, data['tilt_deg']),
                           z_m=np.interp(ts, t, data['z_m']))
            columns.update(zip(['base_' + k for k in BASE[:3]], heading.apply(pos).T))
            columns.update(zip(quat, (heading * orient(np.minimum(ts, t[-1]))).as_quat().T))
            # Native joint and gimbal stamps are denser than the 40 Hz join.
            for j, key in enumerate(JOINTS):
                columns[key] = np.interp(ts, rotor[:, 0], rotor[:, 7+j])
            angles = np.degrees(np.arccos(np.clip(rotor[:, 3:7].min(axis=1), -1, 1)))
            columns['rotor_deg'] = np.interp(ts, rotor[:, 0], angles)
            flight = np.rec.fromarrays(list(columns.values()), names=list(columns))
            # Interpolate the recorded 10 Hz input at its source ticks.
            u = np.arange(a, b+1, 4)
            values = np.column_stack([np.interp(ts, t[u], data[k][u]) for k in keys])
            inputs = [dict(zip([k[6:] for k in keys], x)) for x in values]
            shots.append(dict(group=group, label=label, seed=seed, segment=seg, flight=flight,
                              inputs=inputs, peaks=peaks, focus=focus, trace=(pt[select], load),
                              start=t[a], stop=end, speed=speed, held=held))
    shots.sort(key=lambda s: s['group'])
    sizes = [len(s['flight']) for s in shots]
    clip = dict(shots=shots, flight=np.concatenate([s['flight'] for s in shots]),
                inputs=[x for s in shots for x in s['inputs']],
                shot_index=np.repeat(np.arange(len(shots)), sizes), cuts=np.cumsum([0] + sizes),
                segment=np.repeat([s['segment'] for s in shots], sizes),
                held=np.concatenate([s['held'] for s in shots]), study_realtime=realtime,
                speed=np.concatenate([s['speed'] for s in shots]))
    clip['commanded'] = measured_clip(clip, None, None, None, dragon, mapper)
    return clip


def load_clip(directory, run, segments, flight=None, windows=None, poses=None, study=False, realtime=False):
    config, device, dragon = samples.load_models(
        str(Path(samples.ROBOTS) / 'dragon/robots/quad/v1_5_202601.urdf.xacro'))
    mapper = shape.make_mapper(device, dragon, config, samples.STARTUP, 'dual_shape', simulation=True)
    if study:
        return prepare_clip(study_clip(directory, mapper, dragon, realtime), mapper, config, device, dragon)
    if poses is not None:
        clip = static_clip(directory / 'static.npz', poses, mapper, config, device, dragon)
        return prepare_clip(clip, mapper, config, device, dragon)
    runs = replay.read_runs(str(directory / 'replay_motion.bag'), f'/both_arms/n{mapper.samples}')
    if not 1 <= run <= len(runs) or not runs[run - 1][0]:
        raise ValueError(f'no bimanual replay for N = {mapper.samples}, run {run}')
    inputs, commands, segment = runs[run - 1]
    first, last = segments or (1, segment[-1] + 1)
    if not 1 <= first <= last <= segment[-1] + 1:
        raise ValueError('segment range outside recorded run')
    indices = np.flatnonzero((segment >= first - 1) & (segment < last))
    if windows:
        clip = flight_windows(flight, windows)
    else:
        clip = playback([inputs[i] for i in indices], commands[indices], segment[indices] + 1,
                        config['update_rate'])
    if flight:
        clip['commanded'] = measured_clip(clip, flight, indices, commands, dragon, mapper)
    return prepare_clip(clip, mapper, config, device, dragon)


def prepare_clip(clip, mapper, config, device, dragon):
    coordinates = shape.HumanCoordinates(device, config['joint_mapping'], bimanual=True)
    angles = np.array([coordinates.values(row) for row in clip['inputs']])
    target = np.array([mapper.human_shape(row) for row in clip['inputs']])
    if 'commanded' not in clip:
        clip['commanded'] = np.array([mapper.dragon_shape(q) for q in clip['commands']])
    length = samples.dragon_length_mm(dragon)
    if 'static' not in clip:
        delta = target - clip['commanded']
        clip['rms'] = np.linalg.norm(delta.reshape(len(delta), -1) * mapper.sqrt_w, axis=1) * length
        clip['ends'] = np.linalg.norm(delta[:, [0, -1]], axis=2) * length
    print(f'{len(angles)} frames, N = {mapper.samples}, DRAGON length = {length:.1f} mm', flush=True)
    return dict(clip, angles=angles, mapper=mapper, dragon=dragon, length=length, target=target)


def view(window, x, y):
    renderer = axes.renderer(window, (x / WIDTH, 1 - (y + ROW) / HEIGHT,
                                      (x + HALF) / WIDTH, 1 - y / HEIGHT))
    lights = vtk.vtkLightKit()
    lights.SetKeyLightIntensity(.86)
    lights.SetKeyToFillRatio(2.4)
    lights.SetKeyToHeadRatio(3.)
    lights.AddLightsToRenderer(renderer)
    return renderer


def bounds(renderer):
    """Project local actor bounds, including the rotor and hand geometry."""
    all_boxes = []
    for item in renderer.GetActors():
        box = np.array(item.GetMapper().GetBounds()).reshape(3, 2)
        matrix = item.GetMatrix()
        rotation = np.array([[matrix.GetElement(i, j) for j in range(4)] for i in range(3)])
        center = (rotation @ np.r_[box.mean(1), 1.]) @ SCREEN
        axis = rotation[:, :3].T @ SCREEN
        radius = (box[:, 1] - box[:, 0]) * .5
        # The mannequin consists solely of transformed unit spheres.
        if isinstance(item.GetMapper().GetInputAlgorithm(), vtk.vtkSphereSource):
            reach = np.linalg.norm(axis, axis=0)
        else:
            reach = radius @ np.abs(axis)
        all_boxes.extend([center - reach, center + reach])
    return np.asarray(all_boxes)


def framing(points, cuts=None):
    """Follow large excursions smoothly while keeping the viewing direction fixed."""
    if cuts is not None:
        # A camera locked to each recorded segment makes position errors
        # visible and avoids panning across unrelated seeds at a cut.
        frames = []
        for a, b in zip(cuts, cuts[1:]):
            part = points[a:b]
            lo, hi = part.min((0, 1)), part.max((0, 1))
            # Reserve the top strip for the panel title and live readings.
            units = np.max((hi - lo) / [HALF - 400, ROW - 118])
            focus = ((lo + hi) / 2 - np.array([64., -34.]) * units) @ SCREEN.T
            frames.extend([(focus, units)] * len(part))
        return frames
    low, high = points.min(1), points.max(1)
    center = gaussian_filter1d((low + high) / 2, .14 * FPS, axis=0, mode='nearest')
    # Only pull back when the full model would otherwise leave the viewport.
    span = high.max(0) - low.min(0)
    desired = np.max(span / [HALF - 450, ROW - 36]) / 1.42
    needed = (2 * np.maximum(high - center, center - low) / [HALF - 268, ROW - 44]).max(1)
    # The maximum spans the full smoothing kernel, so no part can get cropped.
    radius = int(.4 * FPS)
    envelope = maximum_filter1d(np.maximum(needed, desired), 2 * radius + 1)
    units = gaussian_filter1d(envelope, radius / 2, truncate=2., mode='nearest')
    assert np.all(units + 1e-10 >= needed)
    return list(zip(center @ SCREEN.T, units))


def fit(renderer, focus, units):
    camera = renderer.GetActiveCamera()
    camera.SetFocalPoint(*focus)
    camera.SetPosition(*(focus + 5 * EYE))
    camera.SetViewUp(*axes.Z)
    camera.SetParallelScale(ROW * units / 2)
    camera.SetClippingRange(.1, 10.)


class Centerline:
    """Put a contrasting outline and the N samples in front of the CAD mesh."""

    def __init__(self, renderer, color):
        rim = (.04, .10, .15)
        self.stroke = [replay.Polyline(renderer, rim, 9.), replay.Polyline(renderer, color, 5.)]
        self.dots = [replay.Points(renderer, rim, 16.), replay.Points(renderer, color, 12.)]

    def update(self, path, samples):
        # Parallel projection leaves the pixel coordinates unchanged along EYE.
        for i, (line, dots) in enumerate(zip(self.stroke, self.dots)):
            line.update(path @ SCREEN @ SCREEN.T + (2 + .01 * i) * EYE)
            dots.update(samples @ SCREEN @ SCREEN.T + (2.02 + .01 * i) * EYE)


class Scene:
    def __init__(self, clip):
        self.clip = clip
        self.window = vtk.vtkRenderWindow()
        self.window.SetOffScreenRendering(True)
        self.window.SetMultiSamples(8)
        self.window.SetSize(WIDTH, HEIGHT)
        human, device, lines, dragon = [view(self.window, x, y) for y in (TOP, TOP + ROW + GAP)
                                        for x in (0, HALF + GAP)]
        self.views = human, device, lines, dragon
        self.human = axes.HumanActors(human)
        # Span the gap between the torso ellipsoid and the two shoulder pivots
        # exposed when the arms rise above the head.
        shoulder = vtk.vtkSphereSource()
        shoulder.SetRadius(1.)
        shoulder.SetPhiResolution(36)
        shoulder.SetThetaResolution(48)
        for side in (-1, 1):
            cap = axes.actor(human, shoulder, (.25, .38, .49))
            axes.pose_actor(cap, [side * .133, 0., .12], np.eye(3), [.085, .067, .064])
        model, _ = axes.load_robot()
        # Use the original N-sweep palette: URDF arm colors and red DRAGON.
        self.device = axes.robot_scene(device, model, lambda _, rgba: rgba[:3])
        self.dragon = axes.robot_scene(dragon, clip['dragon'].model, lambda *_: replay.DRAGON_RED)
        for _, _, actor in self.device.items + self.dragon.items:
            # Keep mechanical edges sharp while smoothing curved STL surfaces.
            mesh = actor.GetMapper()
            normals = vtk.vtkPolyDataNormals()
            normals.SetInputConnection(mesh.GetInputConnection(0, 0))
            normals.SetFeatureAngle(38.)
            mesh.SetInputConnection(normals.GetOutputPort())
            actor.GetProperty().SetInterpolationToPhong()
            actor.GetProperty().SetAmbient(.12)
            actor.GetProperty().SetSpecular(.19)
            actor.GetProperty().SetSpecularPower(28.)
        mapper = clip['mapper']
        # Express both centerlines in the mounted operator frame.
        mount = model.joints['mount']['origin']
        self.rotation = mount[:3, :3] @ mapper.human_alignment.T
        self.placement = np.eye(4)
        self.placement[:3, :3] = self.rotation @ mapper.dragon_alignment
        self.curves = [replay.Polyline(lines, color, 7.) for color in LINE_COLORS]
        self.dots = [replay.Points(lines, color, 15.) for color in ((.44, .94, 1.), (1., .76, .40))]
        self.gaps = [replay.Polyline(lines, (.43, .55, .63), 1.8) for _ in range(mapper.samples)]
        self.samples = np.stack([clip['target'], clip['commanded']], axis=1) @ self.rotation.T
        self.samples *= clip['length'] / 1000
        self.paths = []
        self.device_paths = []

        # Plan all camera movements before rendering. Use actual link extents
        # and the whole polyline, not just the sampled points.
        body, cad, lower, flight_boxes = [], [], [], []
        self.flight_paths = []
        for i, held in enumerate(clip['held']):
            if i == 0 or not held or not clip['held'][i - 1]:
                self.pose_input(i)
                body_box, cad_box = bounds(human), bounds(device)
            body.append(body_box)
            tail = self.pose_dragon(i)
            # Retain the true corners between samples, including pitch/yaw spacers.
            points = mapper.human.points(clip['inputs'][i])
            length = np.linalg.norm(np.diff(points, axis=0), axis=1).sum()
            physical = points @ mount[:3, :3].T + mount[:3, 3]
            self.device_paths.append(physical)
            cad.append(np.vstack([cad_box, physical @ SCREEN]))
            target = physical - physical[3:5].mean(0)
            target *= clip['length'] / (1000 * length)
            links = clip['dragon'].points(clip['commands'][i])
            result = links @ tail[:3, :3].T + tail[:3, 3]
            self.paths.append([target, result])
            if 'world' in clip:
                world = self.world_tail
                self.flight_paths.append(links @ world[:3, :3].T + world[:3, 3])
                flight_boxes.append(bounds(dragon))
                lower.append(np.vstack([target @ SCREEN, result @ SCREEN]))
            else:
                lower.append(np.vstack([bounds(dragon), target @ SCREEN, result @ SCREEN]))
        # Catch coordinate, scale or endpoint mistakes before encoding any frames.
        resampled = np.array([[replay.resample(p, mapper.samples) for p in pair] for pair in self.paths])
        np.testing.assert_allclose(resampled, self.samples, atol=1e-8)
        cuts = clip.get('cuts')
        shared = framing(np.asarray(lower), cuts)
        flight_camera = shared
        if flight_boxes:
            replay._grid(dragon, half_x=2., half_y=2., z=0.)
            flight_camera = framing(np.asarray(flight_boxes), cuts)
        self.cameras = framing(np.asarray(body), cuts), framing(np.asarray(cad), cuts), shared, flight_camera
        self.overlays = [Centerline(view, color) for view, color in zip((device, dragon), LINE_COLORS)]
        self.capture = vtk.vtkWindowToImageFilter()
        self.capture.SetInput(self.window)
        self.capture.ReadFrontBufferOff()
        self.capture.ShouldRerenderOff()

    def pose_input(self, i):
        angles = self.clip['angles'][i]
        self.human.update_arms({-1: angles[:7], 1: angles[7:]})
        self.device.update(self.clip['inputs'][i], np.eye(4))

    def pose_dragon(self, i):
        values = dict(zip(shape.DRAGON_JOINTS, self.clip['commands'][i]))
        if 'world' in self.clip:
            values.update(self.clip['gimbals'][i])
        poses = replay.link_poses(self.dragon.model, values)
        frame = poses['fc'].copy()
        frame[:3, 3] = poses['inter_joint2'][:3, 3]
        transform = self.placement @ np.linalg.inv(frame)
        tail = poses['link4'] @ shape.transform(self.clip['dragon'].tail)
        display = transform
        if 'world' in self.clip:
            display = self.clip['world'][i] @ np.linalg.inv(poses['fc'])
            self.world_tail = display @ tail
        self.dragon.update(values, display)
        return transform @ tail

    def image(self, i):
        for renderer, camera in zip(self.views, self.cameras):
            fit(renderer, *camera[i])
        self.pose_input(i)
        self.pose_dragon(i)
        for j in range(2):
            self.curves[j].update(self.paths[i][j])
            self.dots[j].update(self.samples[i, j])
        for j, line in enumerate(self.gaps):
            line.update(self.samples[i, :, j])
        device = self.device_paths[i]
        self.overlays[0].update(device, replay.resample(device, self.clip['mapper'].samples))
        if self.flight_paths:
            path = self.flight_paths[i]
            self.overlays[1].update(path, replay.resample(path, self.clip['mapper'].samples))
        else:
            self.overlays[1].update(self.paths[i][1], self.samples[i, 1])
        return axes.image(self.window, self.capture)


class Overlay:
    def __init__(self, clip):
        self.clip = clip
        fonts = Path('/usr/share/fonts/truetype/lato')
        self.font = {size: ImageFont.truetype(str(fonts / f'Lato-{style}.ttf'), size)
                     for size, style in [(26, 'Semibold'), (31, 'Semibold'), (36, 'Bold'),
                                         (45, 'Bold'), (54, 'Heavy')]}
        self.peak = max(100, np.ceil(clip['rms'].max() / 100) * 100)
        self.graph = list(zip(np.linspace(1150, WIDTH - 55, len(clip['rms'])),
                              HEIGHT - 29 - clip['rms'] / self.peak * 102))
        self.boundaries = [self.graph[i][0] for i in np.flatnonzero(np.diff(clip['segment'])) + 1]

    def draw(self, image, i):
        clip = self.clip
        draw = ImageDraw.Draw(image)

        def text(x, y, string, size=31, color=WHITE, anchor='lm'):
            draw.text((x, y), string, font=self.font[size], fill=color, anchor=anchor)

        for box in [(0, 0, WIDTH, TOP - 1), (0, FOOT, WIDTH, HEIGHT), (HALF, TOP, HALF + GAP - 1, FOOT),
                    (0, TOP + ROW, WIDTH, TOP + ROW + GAP - 1)]:
            draw.rectangle(box, fill=axes.BACKGROUND)
        flying = 'flight' in clip
        static = clip.get('static')
        shot = clip['shots'][clip['shot_index'][i]] if 'shots' in clip else None
        text(37, 28, 'DRAGON Hover Simulation' if flying else 'Centerline Sampling Simulation', 45)
        subtitle = 'Bimanual shape mapping  /  Gazebo' if flying else 'Selecting the sample count N'
        if shot:
            subtitle = 'Phase 2   /   Bimanual ROM inputs   /   Gazebo'
        elif static:
            subtitle = f'Phase 1   /   Selecting N from {static["total"]:,} static bimanual ROM poses'
        text(40, 73, subtitle, 26, MUTED)
        text(720 if shot else 891, 47, f'N = {clip["mapper"].samples}', 36, CYAN)
        label = (f"Segment  {clip['segment'][i]:02d}" if clip.get('realtime') else
                 f'Pose  {1 + i // (2 * FPS):02d} / {len(self.graph) // (2 * FPS)}')
        if shot:
            text(1070, 47, f'Clip  {1 + clip["shot_index"][i]:02d} / {len(clip["shots"])}', 36)
            text(1480, 47, f'Seed  {shot["seed"]}     Segment  {shot["segment"]:02d}', 31)
            text(HALF - 38, TOP + 38, shot['label'], 31, AMBER, 'rm')
            text(2135, 47, f'{clip["elapsed"][i]:.1f} s', 31, MUTED, 'rm')
            text(WIDTH - 42, 47, f'{clip["speed"][i]:.1f}× playback', 31, MUTED, 'rm')
        else:
            text(1490, 47, label, 36, WHITE, 'rm')
        if static:
            k = clip['segment'][i] - 1
            text(2010, 47, f'Seed  {static["seed"][k]}     Sample  {static["pose"][k]:03d}', 31, MUTED, 'rm')
            text(WIDTH - 42, 47, 'Static pose' if clip['held'][i] else 'Transition', 31,
                 CYAN if clip['held'][i] else MUTED, 'rm')
        elif not shot:
            text(2010, 47, f'{clip["elapsed"][i]:.1f} s  simulated', 31, MUTED, 'rm')
            text(WIDTH - 42, 47, f'{clip["speed"][i]:.1f}× playback', 31, MUTED, 'rm')
        bottom = TOP + ROW + GAP
        for x, y, label in [(0, TOP, 'Human'), (HALF + GAP, TOP, 'Dracomancer'),
                            (0, bottom, 'Centerlines'), (HALF + GAP, bottom, 'DRAGON')]:
            text(x + 37, y + 38, label, 36)
        if not static:
            text(WIDTH - 38, TOP + 38, 'Input held' if clip['held'][i] else 'Input moving',
                 31, MUTED if clip['held'][i] else CYAN, 'rm')
        if flying:
            state = clip['flight'][i]
            text(WIDTH - 38, bottom + 38, 'HOVER' if shot else 'World frame', 31, CYAN if shot else AMBER, 'rm')
            text(HALF + GAP + 37, bottom + 91, f"Height  {state['z_m']:.3f} m", 26)
            text(HALF + GAP + 37, bottom + 130, f"Tilt  {state['tilt_deg']:.1f}°", 26)
            if shot:
                text(HALF + GAP + 37, bottom + 169, f"Rotor tilt  {state['rotor_deg']:.1f}°", 26)
            text(37, bottom + 201, 'Body frame', 26, MUTED)
            if clip.get('realtime'):
                if np.isfinite(state['fc_f_min_N']):
                    text(WIDTH - 38, bottom + 91, f"Force margin   {state['fc_f_min_N']:+.2f} N", 26, WHITE, 'rm')
                if np.isfinite(state['fc_t_min_Nm']):
                    text(WIDTH - 38, bottom + 130, f"Torque margin   {state['fc_t_min_Nm']:.2f} N·m", 26, WHITE, 'rm')
                if 'pid_divergent' in state.dtype.names and state['pid_divergent'] == 1:
                    text(HALF + GAP + 37, bottom + 169, 'PID limit exceeded', 26, AMBER)
        elif not static:
            text(WIDTH - 38, bottom + 38, 'Command', 31, AMBER, 'rm')
        x = 39
        for offset, color, label in [(100, CYAN, 'Target'), (148, AMBER, 'DRAGON')]:
            y = bottom + offset
            draw.line((x, y, x + 51, y), fill=color, width=6)
            draw.ellipse((x + 18, y - 8, x + 34, y + 8), fill=color)
            text(x + 68, y, label, 31, color)

        rms = clip['rms'][i]
        if shot:
            text(HALF - 38, bottom + 38, f'3D RMSE   {rms:.1f} mm', 31, WHITE, 'rm')
            # Peaks and the graph include every PID update, regardless of playback rate.
            from hover_report import LIMITS
            for j, (name, value, limit) in enumerate(zip(('XY', 'Z', 'Yaw'), shot['peaks'], LIMITS.values())):
                x = 40 + 420 * j
                unit = 'mm' if j < 2 else 'rad'
                current = f'{value * 1000:.1f}' if j < 2 else f'{value:.4f}'
                bound = f'{limit * 1000:.0f}' if j < 2 else f'{limit:.2f}'
                text(x, FOOT + 33, name + ' peak', 31, MUTED)
                text(x, FOOT + 87, current, 45)
                text(x + 338, FOOT + 90, f'/ {bound} {unit}', 31, MUTED, 'rm')
                draw.line((x, FOOT + 132, x + 338, FOOT + 132), fill='#334858', width=9)
                draw.line((x, FOOT + 132, x + 338 * value / limit, FOOT + 132),
                          fill=AMBER if shot['group'] == j + 1 else CYAN, width=9)
            draw.line((HALF, FOOT + 22, HALF, HEIGHT - 22), fill='#334858', width=2)
            times, ratio = shot['trace']
            text(1324, FOOT + 44, 'Max error / limit', 31, MUTED)
            text(1324, FOOT + 103, f'Peak  {ratio.max():.1%}', 36, WHITE)
            x0, x1, y0 = 1720, WIDTH - 42, HEIGHT - 28
            scale = (x1 - x0) / (shot['stop'] - shot['start'])
            for y, label in [(y0 - 104, '100%'), (y0, '0')]:
                text(x0 - 20, y, label, 26, MUTED, 'rm')
                draw.line((x0, y, x1, y), fill='#455e71', width=2)
            points = list(zip(x0 + scale * (times - shot['start']), y0 - 104 * ratio))
            draw.line(points, fill=CYAN, width=4)
            elapsed = clip['elapsed'][i]
            x = x0 + scale * (elapsed - shot['start'])
            y = y0 - 104 * np.interp(elapsed, times, ratio)
            draw.line((x, y0 - 104, x, y0), fill=WHITE, width=2)
            draw.ellipse((x - 9, y - 9, x + 9, y + 9), fill=WHITE)
            return
        if static:
            # Separate the fit residual from the N-dependent discretization error.
            for x, label, value in [(38, 'Target RMSE', rms), (460, 'Max endpoint error', max(clip['ends'][i]))]:
                text(x, FOOT + 42, label, 31, MUTED)
                text(x, FOOT + 103, f'{value:.1f} mm', 54)
            text(300, FOOT + 106, f'{rms / clip["length"]:.1%}', 31, CYAN)
            draw.line((850, FOOT + 25, 850, HEIGHT - 25), fill='#334858', width=2)
            text(900, FOOT + 42, 'Sampling error vs. dense fit', 31, MUTED)
            for x, key, label in [(900, 'shift', 'RMS'), (1215, 'end', 'Max end')]:
                text(x, FOOT + 106, label, 26, MUTED)
                val = f'{static[key][k]:.2f} mm' if clip['held'][i] else '—'
                text(x + (78 if key == 'shift' else 123), FOOT + 104, val, 36, AMBER)
            # Each bar is one measured pose. Transitions add no samples.
            draw.line((1578, FOOT + 25, 1578, HEIGHT - 25), fill='#334858', width=2)
            text(1626, FOOT + 42, 'Target RMSE', 31, MUTED)
            text(1626, FOOT + 102, 'by pose', 26, MUTED)
            pitch = (WIDTH - 45 - 1870) / len(static['fit'])
            for p, val in enumerate(static['fit']):
                x = 1870 + pitch * p
                y = HEIGHT - 29 - 101 * val / self.peak
                color = CYAN if p == k else ('#417485' if p < k else '#334858')
                draw.rectangle((x, y, x + .75 * pitch, HEIGHT - 29), fill=color)
            return
        text(40, FOOT + 44, '3D shape error  /  RMS', 31, MUTED)
        text(38, FOOT + 104, f'{rms:.1f} mm', 54)
        text(311, FOOT + 106, f'{rms / clip["length"]:.1%}', 36, CYAN)
        text(535, FOOT + 44, 'Max endpoint error', 31, MUTED)
        text(533, FOOT + 104, f'{max(clip["ends"][i]):.1f} mm', 54)
        text(1125, FOOT + 79, 'RMS', 26, CYAN, 'rm')
        for x in self.boundaries:
            draw.line((x, HEIGHT - 131, x, HEIGHT - 29), fill='#263746', width=2)
        for y, label in [(HEIGHT - 131, f'{self.peak:.0f} mm'), (HEIGHT - 29, '0')]:
            text(1125, y, label, 26, MUTED, 'rm')
            draw.line((1150, y, WIDTH - 55, y), fill='#334858', width=2)
        draw.line(self.graph, fill='#51697c', width=4)
        draw.line(self.graph[:i + 1], fill=CYAN, width=4)
        x, y = self.graph[i]
        draw.line((x, HEIGHT - 131, x, HEIGHT - 29), fill=WHITE, width=2)
        draw.ellipse((x - 10, y - 10, x + 10, y + 10), fill=WHITE, outline=CYAN, width=3)


def render(clip, output, preview):
    scene = Scene(clip)
    overlay = Overlay(clip)
    output.mkdir(parents=True, exist_ok=True)

    def frame(i):
        image = scene.image(i)
        overlay.draw(image, i)
        return image

    if preview:
        for i in (0, np.argmin(clip['rms']), np.argmax(clip['rms']), len(clip['rms']) - 1):
            frame(i).save(output / f'frame{i:04d}.png')
        return

    if 'shots' in clip:
        with (output / 'clips.csv').open('x') as stream:
            writer = csv.writer(stream, lineterminator='\n')
            writer.writerow(['clip', 'start_video_s', 'end_video_s', 'seed', 'segment', 'feature', 'start_sim_s',
                             'end_sim_s', 'focus_sim_s', 'peak_xy_m', 'peak_abs_z_m', 'peak_abs_yaw_rad'])
            for k, shot in enumerate(clip['shots']):
                writer.writerow([k+1, clip['cuts'][k] / FPS, clip['cuts'][k+1] / FPS,
                                 shot['seed'], shot['segment'], shot['label'],
                                 shot['start'], shot['stop'], shot['focus'], *shot['peaks']])
    args = ['ffmpeg', '-nostdin', '-loglevel', 'error', '-n', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
            '-s', f'{WIDTH}x{HEIGHT}', '-r', str(FPS), '-i', 'pipe:0', '-vf', 'scale=out_color_matrix=bt709',
            '-c:v', 'libx264', '-crf', '17' if clip.get('study_realtime') else '15',
            '-preset', 'medium', '-pix_fmt', 'yuv420p',
            '-colorspace', 'bt709', '-color_trc', 'bt709', '-color_primaries', 'bt709',
            '-movflags', '+faststart', str(output / 'mapping.mp4')]
    with subprocess.Popen(args, stdin=subprocess.PIPE) as encoder, (output / 'errors.csv').open('x') as file:
        writer = csv.writer(file, lineterminator='\n')
        static = clip.get('static')
        if 'shots' in clip:
            writer.writerow(['frame', 'video_s', 'clip', 'seed', 'segment', 'elapsed_sim_s', 'held', 'playback_speed',
                             'target_rmse_mm', 'max_end_mm', 'height_m', 'body_tilt_deg', 'max_rotor_tilt_deg'])
        elif static:
            writer.writerow(['frame', 'video_s', 'pose', 'held', 'N', 'target_rmse_mm', 'right_end_mm',
                             'left_end_mm', 'max_end_mm', 'source_row', 'seed', 'source_pose', 'reference_N',
                             'sampling_rmse_mm', 'max_endpoint_shift_mm'])
        else:
            writer.writerow(['frame', 'video_s', 'elapsed_sim_s', 'segment', 'held', 'rms_mm', 'rms_percent',
                             'right_end_mm', 'left_end_mm', 'max_end_mm', 'playback_speed'])
        for i, rms in enumerate(clip['rms']):
            encoder.stdin.write(frame(i).tobytes())
            if 'shots' in clip:
                k = clip['shot_index'][i]
                shot, state = clip['shots'][k], clip['flight'][i]
                writer.writerow([i + 1, i / FPS, k + 1, shot['seed'], shot['segment'], clip['elapsed'][i],
                                 int(clip['held'][i]), clip['speed'][i], rms, max(clip['ends'][i]),
                                 state['z_m'], state['tilt_deg'], state['rotor_deg']])
            elif static:
                k = clip['segment'][i] - 1
                source = [static['row'][k], static['seed'][k], static['pose'][k], static['reference'],
                          static['shift'][k], static['end'][k]] if clip['held'][i] else [''] * 6
                writer.writerow([i + 1, i / FPS, k + 1, int(clip['held'][i]), clip['mapper'].samples, rms,
                                 *clip['ends'][i], max(clip['ends'][i]), *source])
            else:
                writer.writerow([i + 1, i / FPS, clip['elapsed'][i], clip['segment'][i], int(clip['held'][i]), rms,
                                 100 * rms / clip['length'], *clip['ends'][i], max(clip['ends'][i]), clip['speed'][i]])
            if i % 100 == 0:
                print(f'Frame {i+1}/{len(clip["rms"])}', flush=True)
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError('ffmpeg encoding failed')
    print(output / 'mapping.mp4')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path, help='output directory of replay_samples.py or hover_study.py')
    parser.add_argument('--study', action='store_true', help='show typical responses and extrema from Phase 2')
    parser.add_argument('--realtime', action='store_true', help='play each complete --study segment at 1x')
    parser.add_argument('--run', type=int, help='one-based run number (default 1)')
    parser.add_argument('--poses', type=int, nargs='+', help='1-based static.npz rows in playback order, at configured N')
    parser.add_argument('--segments', type=int, nargs=2, metavar=('FIRST', 'LAST'), help='inclusive range')
    parser.add_argument('--preview', action='store_true', help='render representative frames only')
    parser.add_argument('--flight', type=Path, help='flight.csv generated by hover_report.py')
    parser.add_argument('--window', nargs=2, type=float, action='append', metavar=('START', 'END'),
                        help='real-time excerpt in seconds from the first replay tick, repeatable')
    parser.add_argument('-o', '--output', type=Path)
    args = parser.parse_args()
    if args.realtime and not args.study:
        parser.error('--realtime requires --study')
    if args.study and (args.poses or args.run is not None or args.segments or args.flight or args.window):
        parser.error('--study selects recorded Phase 2 runs and excludes other input options')
    if args.poses and (args.run is not None or args.segments or args.flight or args.window):
        parser.error('--poses selects independent static data and excludes replay options')
    if args.window:
        if not args.flight or args.segments:
            parser.error('--window requires --flight and excludes --segments')
        FPS = 40
    name = 'realtime' if args.realtime else ('flight' if args.study else 'mapping')
    output = args.output or Path(figure_dir(name))
    render(load_clip(args.directory, 1 if args.run is None else args.run, args.segments, args.flight, args.window,
                     args.poses, args.study, args.realtime), output, args.preview)
