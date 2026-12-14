#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""Top-down video of a move-and-wait replay (replay_motion.bag), rendered with VTK.

Layout follows figures/20261127_144120_shape_demo_*/shape-mashup.mp4 (right,
top-down view): DRAGON meshes (left; selected N solid red, N_REF translucent
white), the length-normalized centerlines (middle; Dracomancer target, DRAGON
at the selected N and at N_REF) and the Dracomancer meshes (right).

Every replay segment (input motion + wait until DRAGON settles) is compressed
to two seconds of video (one posture per 2 s; the speed-up against the
simulated time is shown on screen). The sample points of the selected N are
drawn on the centerlines and over both robots. Dracomancer is seen from the
world +z (top), using the mount joint of dracomancer.urdf.xacro, and rotated
by 180 deg about z. Each element is zoomed to fill its third of the frame
(the zoom is printed in its caption). The clip holds
--segments consecutive segments of one random motion and contains the segment
with the largest settled free-end gap between the two N.

Segments are recovered from the bag: the Dracomancer input is held (identical
messages) while waiting, and the runs are separated by >= 5 s gaps.

  ./shape_video.py REPLAY_DIR [--n 20] [--reference 1000] [--segments 15]
"""

import argparse
import csv
import os
import subprocess
import xml.etree.ElementTree as ET

import numpy as np

import arm_motion as A
import plot_samples as P
from retarget import shape as S

WIDTH, HEIGHT, FPS = 1600, 900, 20
BACKGROUND, BAR = (0.20, 0.20, 0.23), (0.13, 0.13, 0.16)
DRAGON_RED = (0.86, 0.10, 0.08)
CYAN, ORANGE, GREEN = (0.20, 0.80, 0.95), (0.98, 0.55, 0.15), (0.45, 0.85, 0.35)
VIEW_SCALE, VIEW_Y = 1.65, 0.2  # half height [m] and vertical centre of the view
# Each element gets one third of the width; its zoom is the largest that keeps every frame of the
# clip inside its slot (between the bottom captions and the centerline legend).
SLOT_FILL = 0.96  # fraction of the slot used by an element
BANDS = {"dragon": (0.11, 0.86), "lines": (0.11, 0.73), "human": (0.11, 0.86)}  # usable screen heights
EXTENT_PERCENTILE = 99  # zoom from the 99th percentile of the per-frame extents (rare frames may clip)
MESH_MARGIN = {"dragon": 0.22, "human": 0.12}  # mesh extent beyond the centerline [m] (rotors, links)
SEGMENT_SECONDS = 2.0  # video seconds per replay segment
LIFT = 2.0  # overlays are drawn above the meshes (top-down, parallel projection)


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("replay_dir", help="output folder of replay_samples.py (contains replay_motion.bag)")
    parser.add_argument("--n", type=int, default=20, help="selected N (bag topics /<mode>/n<N>/...)")
    parser.add_argument("--reference", type=int, default=1000, help="reference N in the bag")
    parser.add_argument("--segments", type=int, default=15, help="segments per video (2 s each)")
    parser.add_argument("--modes", nargs="+", choices=P.MODES, default=P.MODES, help="arm configurations in the bag")
    parser.add_argument("--dragon-xacro", default=os.path.join(
        P.ROBOTS, "dragon", "robots", "quad", "v1_5_202601.urdf.xacro"))
    return parser.parse_args()


# ---------------------------------------------------------------- URDF scene

def _resolve(filename):
    import rospkg
    if filename.startswith("package://"):
        package, path = filename[len("package://"):].split("/", 1)
        return os.path.join(rospkg.RosPack().get_path(package), path)
    return filename


def link_poses(model, values):
    """World (root) transform of every link; unset movable joints are at 0."""
    children = {}
    for joint in model.joints.values():
        children.setdefault(joint["parent"], []).append(joint)
    poses, stack = {model.root: np.eye(4)}, [model.root]
    while stack:
        parent = stack.pop()
        for joint in children.get(parent, []):
            pose = poses[parent].dot(joint["origin"])
            if joint["kind"] in ("revolute", "continuous"):
                motion = np.eye(4)
                motion[:3, :3] = S.joint_rotation(joint, values.get(joint["name"], 0.0))
                pose = pose.dot(motion)
            poses[joint["child"]] = pose
            stack.append(joint["child"])
    return poses


class RobotActors:
    """VTK actors of every URDF visual, posed per frame."""

    def __init__(self, renderer, model, color_of, opacity=1.0, opacity_of=None):
        import vtk
        self.model, self.items = model, []
        root = ET.fromstring(model.xml)
        materials = {m.get("name"): m.find("color") for m in root.findall("material")}
        for link in root.findall("link"):
            for visual in link.findall("visual"):
                geometry = visual.find("geometry")
                source = self._source(geometry)
                if source is None:
                    continue
                origin = visual.find("origin")
                local = S.transform(*(([float(v) for v in origin.get(k, "0 0 0").split()] for k in ("xyz", "rpy"))
                                      if origin is not None else ([0, 0, 0], [0, 0, 0])))
                mesh = geometry.find("mesh")
                if mesh is not None and mesh.get("scale"):
                    local = local.dot(np.diag([float(v) for v in mesh.get("scale").split()] + [1.0]))
                material = visual.find("material")
                color = material.find("color") if material is not None else None
                if color is None and material is not None:
                    color = materials.get(material.get("name"))
                rgba = [float(v) for v in color.get("rgba").split()] if color is not None else None
                mapper = vtk.vtkPolyDataMapper()
                mapper.SetInputConnection(source.GetOutputPort())
                actor = vtk.vtkActor()
                actor.SetMapper(mapper)
                actor.GetProperty().SetColor(*color_of(link.get("name"), rgba))
                actor.GetProperty().SetOpacity(opacity_of(link.get("name")) if opacity_of else opacity)
                actor.GetProperty().SetSpecular(0.3)
                renderer.AddActor(actor)
                self.items.append((link.get("name"), local, actor))

    @staticmethod
    def _source(geometry):
        import vtk
        mesh, cylinder = geometry.find("mesh"), geometry.find("cylinder")
        box, sphere = geometry.find("box"), geometry.find("sphere")
        if mesh is not None:
            source = vtk.vtkSTLReader()
            source.SetFileName(_resolve(mesh.get("filename")))
        elif cylinder is not None:  # VTK cylinders are along y; URDF along z
            source = vtk.vtkTransformPolyDataFilter()
            raw = vtk.vtkCylinderSource()
            raw.SetRadius(float(cylinder.get("radius")))
            raw.SetHeight(float(cylinder.get("length")))
            raw.SetResolution(32)
            turn = vtk.vtkTransform()
            turn.RotateX(90)
            source.SetInputConnection(raw.GetOutputPort())
            source.SetTransform(turn)
        elif box is not None:
            source = vtk.vtkCubeSource()
            x, y, z = (float(v) for v in box.get("size").split())
            source.SetXLength(x), source.SetYLength(y), source.SetZLength(z)
        elif sphere is not None:
            source = vtk.vtkSphereSource()
            source.SetRadius(float(sphere.get("radius")))
        else:
            return None
        source.Update()
        return source

    def update(self, values, placement):
        import vtk
        poses = link_poses(self.model, values)
        for name, local, actor in self.items:
            matrix = vtk.vtkMatrix4x4()
            pose = placement.dot(poses[name]).dot(local)
            for r in range(4):
                for c in range(4):
                    matrix.SetElement(r, c, pose[r, c])
            actor.SetUserMatrix(matrix)


class Points:
    """Sample points drawn as spheres."""

    def __init__(self, renderer, color, size=9.0):
        import vtk
        self.points, self.verts = vtk.vtkPoints(), vtk.vtkCellArray()
        self.data = vtk.vtkPolyData()
        self.data.SetPoints(self.points)
        self.data.SetVerts(self.verts)
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputData(self.data)
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        actor.GetProperty().SetColor(*color)
        actor.GetProperty().SetPointSize(size)
        actor.GetProperty().SetRenderPointsAsSpheres(True)
        renderer.AddActor(actor)

    def update(self, points):
        self.points.Reset()
        self.verts.Reset()
        for p in points:
            self.verts.InsertNextCell(1)
            self.verts.InsertCellPoint(self.points.InsertNextPoint(*p))
        self.points.Modified()
        self.verts.Modified()
        self.data.Modified()


def resample(points, count):
    """`count` points at equal arc length along a polyline."""
    points = np.asarray(points)
    arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    s = np.linspace(0, arc[-1], count)
    return np.column_stack([np.interp(s, arc, points[:, k]) for k in range(3)])


class Polyline:
    def __init__(self, renderer, color, width=4.0):
        import vtk
        self.points, self.lines = vtk.vtkPoints(), vtk.vtkCellArray()
        self.data = vtk.vtkPolyData()
        self.data.SetPoints(self.points)
        self.data.SetLines(self.lines)
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputData(self.data)
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        actor.GetProperty().SetColor(*color)
        actor.GetProperty().SetLineWidth(width)
        actor.GetProperty().SetLighting(False)
        renderer.AddActor(actor)

    def update(self, points):
        self.points.Reset()
        self.lines.Reset()
        self.lines.InsertNextCell(len(points))
        for i, p in enumerate(points):
            self.points.InsertNextPoint(*p)
            self.lines.InsertCellPoint(i)
        self.points.Modified()
        self.lines.Modified()
        self.data.Modified()


def _text(renderer, text, x, y, size, color=(0.92, 0.92, 0.94), bold=True, justify="center"):
    import vtk
    actor = vtk.vtkTextActor()
    actor.SetInput(text)
    prop = actor.GetTextProperty()
    prop.SetFontSize(size), prop.SetColor(*color), prop.SetBold(bold), prop.SetFontFamilyToArial()
    prop.SetJustificationToCentered() if justify == "center" else prop.SetJustificationToLeft()
    prop.SetVerticalJustificationToCentered()
    actor.GetPositionCoordinate().SetCoordinateSystemToNormalizedViewport()
    actor.SetPosition(x, y)
    renderer.AddActor2D(actor)
    return actor


def _bar(renderer, y0, y1):
    import vtk
    points = vtk.vtkPoints()
    for x, y in ((0, y0), (1, y0), (1, y1), (0, y1)):
        points.InsertNextPoint(x, y, 0)
    cells = vtk.vtkCellArray()
    cells.InsertNextCell(4)
    for i in range(4):
        cells.InsertCellPoint(i)
    data = vtk.vtkPolyData()
    data.SetPoints(points)
    data.SetPolys(cells)
    coordinate = vtk.vtkCoordinate()
    coordinate.SetCoordinateSystemToNormalizedViewport()
    mapper = vtk.vtkPolyDataMapper2D()
    mapper.SetInputData(data)
    mapper.SetTransformCoordinate(coordinate)
    actor = vtk.vtkActor2D()
    actor.SetMapper(mapper)
    actor.GetProperty().SetColor(*BAR)
    renderer.AddActor2D(actor)


def _grid(renderer, half_x=3.6, half_y=2.4, step=0.5, z=-2.5):
    import vtk
    points, cells = vtk.vtkPoints(), vtk.vtkCellArray()
    lines = [((x, -half_y), (x, half_y)) for x in np.arange(-half_x, half_x + 1e-9, step)]
    lines += [((-half_x, y), (half_x, y)) for y in np.arange(-half_y, half_y + 1e-9, step)]
    for a, b in lines:
        i = points.InsertNextPoint(a[0], a[1], z)
        j = points.InsertNextPoint(b[0], b[1], z)
        cells.InsertNextCell(2)
        cells.InsertCellPoint(i)
        cells.InsertCellPoint(j)
    data = vtk.vtkPolyData()
    data.SetPoints(points)
    data.SetLines(cells)
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputData(data)
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.GetProperty().SetColor(0.42, 0.42, 0.46)
    actor.GetProperty().SetLighting(False)
    renderer.AddActor(actor)


def _rz(angle, offset):
    pose = np.eye(4)
    pose[:3, :3] = S.rpy_matrix([0, 0, angle])
    pose[0, 3] = offset
    return pose


# ---------------------------------------------------------------- bag -> segments

def read_runs(bag_path, prefix):
    """[(inputs, commands, segment index per frame)] per random motion of one N."""
    import rosbag
    schedule = os.path.join(os.path.dirname(bag_path), "runs.csv")
    frames = {}
    if os.path.isfile(schedule):
        with open(schedule) as stream:
            frames = {int(r["run"]): int(r.get("segment_frames", 0)) for r in csv.DictReader(stream)
                      if prefix == f'/both_arms/n{r["N"]}'}
    series = {}
    with rosbag.Bag(bag_path) as bag:
        for kind in ("dracomancer/joint_states", "dragon/joints_ctrl"):
            series[kind] = [(t.to_sec(), dict(zip(m.name, m.position)))
                            for _, m, t in bag.read_messages(topics=["%s/%s" % (prefix, kind)])]
    times = np.array([t for t, _ in series["dracomancer/joint_states"]])
    breaks = np.r_[0, np.nonzero(np.diff(times) > 5.0)[0] + 1, len(times)]
    runs = []
    for a, b in zip(breaks[:-1], breaks[1:]):
        inputs = [v for _, v in series["dracomancer/joint_states"][a:b]]
        commands = np.array([[v[n] for n in S.DRAGON_JOINTS] for _, v in series["dragon/joints_ctrl"][a:b]])
        # Continuous schedules have fixed input windows, including any
        # repeated samples. Only legacy schedules infer waits from the input.
        width = frames.get(len(runs) + 1, 0)
        if width:
            runs.append((inputs, commands, np.arange(len(inputs)) // width))
            continue
        held = np.r_[False, [inputs[i] == inputs[i - 1] for i in range(1, len(inputs))]]
        # A segment starts where the input moves again after being held.
        starts = np.r_[0, np.nonzero(held[:-1] & ~held[1:])[0] + 1]
        segment = np.zeros(len(inputs), int)
        for k, s in enumerate(starts):
            segment[s:] = k
        runs.append((inputs, commands, segment))
    return runs


def render(replay_dir, n, reference, segments, dragon_xacro, *, modes=P.MODES):
    import vtk
    config, human, dragon = P.load_models(dragon_xacro)
    length = P.dragon_length_mm(dragon)
    dragon_model = S.UrdfModel(subprocess.run(["xacro", dragon_xacro], capture_output=True, check=True,
                                              text=True).stdout)
    bag = os.path.join(replay_dir, "replay_motion.bag")
    outputs = []
    for mode in modes:
        selected = read_runs(bag, "%s/n%d" % (P.TOPICS[mode], n))
        base = read_runs(bag, "%s/n%d" % (P.TOPICS[mode], reference))
        mapper = S.make_mapper(human, dragon, dict(config, samples=200, weights=P.trapezoid(200)),
                               P.STARTUP, mode, simulation=True)
        centered = mode != "shape"
        shape = lambda q: dragon.centerlines(np.atleast_2d(q), 200, mapper.dragon_alignment, centered)
        ends = [-1] if mode == "shape" else [0, -1]
        # Settled free-end gap per segment -> clip around the largest one.
        worst = (-1.0, 0, 0)
        for r, ((_, cmd_n, seg_n), (_, cmd_b, seg_b)) in enumerate(zip(selected, base)):
            count = min(seg_n.max(), seg_b.max()) + 1
            last = lambda cmd, seg: cmd[[np.nonzero(seg == k)[0][-1] for k in range(count)]]
            d_n, d_b = shape(last(cmd_n, seg_n)), shape(last(cmd_b, seg_b))
            gap = np.max([np.linalg.norm(d_n[:, e] - d_b[:, e], axis=1) for e in ends], axis=0)
            k = int(np.argmax(gap))
            if gap[k] > worst[0]:
                worst = (gap[k], r, k, count)
        _, r, k, count = worst
        first = int(np.clip(k - 2 * segments // 3, 0, max(0, count - segments)))
        inputs_n, cmd_n, seg_n = selected[r]
        _, cmd_b, seg_b = base[r]
        per_segment = int(round(FPS * SEGMENT_SECONDS))
        plan = []  # (segment, selected-N index, reference index, simulated seconds of the segment)
        for segment in range(first, min(first + segments, count)):
            frames_n, frames_b = np.nonzero(seg_n == segment)[0], np.nonzero(seg_b == segment)[0]
            for f in range(per_segment):  # each run at its own pace within the segment
                plan.append((segment, frames_n[int(f * len(frames_n) / per_segment)],
                             frames_b[int(f * len(frames_b) / per_segment)], len(frames_n) / 10.0))
        # Dracomancer from the world +z, turned 180 deg about z, centred between the shoulders.
        human_rotation = S.rpy_matrix([0, 0, np.pi]).dot(A.MOUNT)
        shoulder_mid = np.array([0.606, 0.0, 0.118])
        human_local = lambda values: (mapper.human.points(values) - shoulder_mid).dot(human_rotation.T)
        # DRAGON and the centerlines are re-centred every frame on their bounding-box centre
        # (2-D, normalized units); Dracomancer keeps one centre for the whole clip.
        box_center = lambda pts: 0.5 * (pts.min(0) + pts.max(0))
        frame_center = lambda d_n, d_b: np.r_[box_center(np.vstack([d_n, d_b])[:, :2]), 0.0]
        sizes = {"dragon": [], "lines": [], "human": []}
        human_points = []
        for _, i, j, _ in plan:
            d_n, d_b = shape(cmd_n[i])[0], shape(cmd_b[j])[0]
            c = frame_center(d_n, d_b)
            pts = np.vstack([d_n, d_b]) - c
            sizes["dragon"].append(np.abs(pts[:, :2]).max(0) * length / 1000.0)
            pts = np.vstack([pts, mapper.human_shape(inputs_n[i]) - c])
            sizes["lines"].append(np.abs(pts[:, :2]).max(0))
            # Both shoulders (and the base between them) are always drawn, also in the single-arm mode.
            shoulders = (np.array([[0.606, 0.165, 0.118], [0.606, -0.165, 0.118]]) - shoulder_mid).dot(human_rotation.T)
            human_points.append(np.vstack([human_local(inputs_n[i]), shoulders])[:, :2])
        if mode == "shape":  # the unused left arm is drawn at its zero pose
            ghost = link_poses(human, {})
            ghost = np.array([pose[:3, 3] for name, pose in ghost.items() if name.startswith("left_")])
            human_points.append(((ghost - shoulder_mid).dot(human_rotation.T))[:, :2])
        human_center = box_center(np.vstack(human_points))
        sizes["human"] = [np.abs(np.vstack([p, human_points[-1]]) - human_center).max(0) if mode == "shape"
                          else np.abs(p - human_center).max(0) for p in human_points]
        extent = {key: np.percentile(np.asarray(v), EXTENT_PERCENTILE, axis=0) + MESH_MARGIN.get(key, 0.0)
                  for key, v in sizes.items()}
        half_width = VIEW_SCALE * WIDTH / HEIGHT
        world_y = lambda v: VIEW_Y - VIEW_SCALE + 2 * VIEW_SCALE * v
        order = ("dragon", "lines", "human")
        band_half = {key: 0.5 * (world_y(BANDS[key][1]) - world_y(BANDS[key][0])) for key in order}
        # Slot widths in proportion to the width each element needs when it fills its band height,
        # so wide elements (DRAGON) get wider slots and every element is as large as possible.
        need = {key: extent[key][0] * band_half[key] / max(extent[key][1], 1e-6) for key in order}
        widths = {key: 2 * half_width * need[key] / sum(need.values()) for key in order}
        OFFSETS, left = {}, -half_width
        for key in order:
            OFFSETS[key] = left + widths[key] / 2
            left += widths[key]
        slot_y, zoom = {}, {}
        for key in order:
            slot_y[key] = 0.5 * (world_y(BANDS[key][0]) + world_y(BANDS[key][1]))
            slot = np.array([widths[key] / 2, band_half[key]]) * SLOT_FILL
            zoom[key] = float(np.min(slot / np.maximum(extent[key], 1e-6)))

        window = vtk.vtkRenderWindow()
        window.SetOffScreenRendering(1)
        window.SetSize(WIDTH, HEIGHT)
        window.SetMultiSamples(8)
        renderer = vtk.vtkRenderer()
        renderer.SetBackground(*BACKGROUND)
        window.AddRenderer(renderer)
        _grid(renderer)
        _bar(renderer, 0.93, 1.0)
        _bar(renderer, 0.0, 0.10)
        red = lambda name, rgba: DRAGON_RED
        white = lambda name, rgba: (0.95, 0.95, 0.95)
        dragon_ghost = RobotActors(renderer, dragon_model, white, opacity=0.25)
        dragon_main = RobotActors(renderer, dragon_model, red)
        # Single arm: the unused left arm is drawn as a faint gray ghost.
        unused = (lambda name: mode == "shape" and name.startswith("left_"))
        dracomancer = RobotActors(renderer, human,
                                  lambda name, rgba: (0.6, 0.6, 0.62) if unused(name) else (
                                      tuple(rgba[:3]) if rgba else (0.5, 0.5, 0.5)),
                                  opacity_of=lambda name: 0.2 if unused(name) else 1.0)
        lines = [Polyline(renderer, CYAN), Polyline(renderer, ORANGE), Polyline(renderer, GREEN, 2.5)]
        dots = [Points(renderer, CYAN), Points(renderer, ORANGE)]
        overlays = [(Polyline(renderer, ORANGE, 3.0), Points(renderer, ORANGE, 8.0)),   # on DRAGON
                    (Polyline(renderer, CYAN, 3.0), Points(renderer, CYAN, 8.0))]       # on Dracomancer
        _text(renderer, "Top-down view", 0.5, 0.965, 26)
        status = _text(renderer, "", 0.5, 0.895, 18, bold=False)
        # Captions under each element (screen x of each group centre).
        screen_x = lambda x: (x + half_width) / (2 * half_width)
        for key, label in (("dragon", "DRAGON"), ("lines", "Centerline"), ("human", "Dracomancer")):
            _text(renderer, label, screen_x(OFFSETS[key]), 0.062, 26)
        _text(renderer, "red: N = %d,  white: N = %d,  drawn x%.2f" % (n, reference, zoom["dragon"]),
              screen_x(OFFSETS["dragon"]), 0.022, 15, bold=False)
        _text(renderer, "dots: %d sample points" % n, screen_x(OFFSETS["lines"]), 0.022, 15, bold=False)
        _text(renderer, "top view (world +z, turned 180 deg), drawn x%.2f" % zoom["human"],
              screen_x(OFFSETS["human"]), 0.022, 15, bold=False)
        # Centerline legend right above the centerline group.
        for row, (label, color) in enumerate((("\u2014 Dracomancer (target)", CYAN),
                                              ("\u2014 DRAGON, N = %d" % n, ORANGE),
                                              ("\u2014 DRAGON, N = %d" % reference, GREEN))):
            _text(renderer, label, screen_x(OFFSETS["lines"]), 0.835 - 0.038 * row, 22, color)
        camera = renderer.GetActiveCamera()
        camera.ParallelProjectionOn()
        camera.SetPosition(0, VIEW_Y, 20)
        camera.SetFocalPoint(0, VIEW_Y, 0)
        camera.SetViewUp(0, 1, 0)
        camera.SetParallelScale(VIEW_SCALE)
        renderer.ResetCameraClippingRange()
        light = vtk.vtkLight()
        light.SetPosition(0, 0, 20)
        light.SetFocalPoint(0, 0, 0)
        renderer.AddLight(light)

        # DRAGON meshes in the same comparison frame as the centerlines (retarget.cpp DragonShape):
        # single arm = link4 frame at the link4 tail, both arms = FC axes about inter_joint2.
        tail = S.transform(config["dragon_tail"])

        def fc(q):
            poses = link_poses(dragon_model, dict(zip(S.DRAGON_JOINTS, q)))
            if mode == "shape":
                frame = poses["link4"].dot(tail)
            else:
                frame = poses["fc"].copy()
                frame[:3, 3] = poses["inter_joint2"][:3, 3]
            return np.linalg.inv(frame)

        human_place = np.eye(4)
        human_place[:3, :3] = zoom["human"] * human_rotation
        human_place[:3, 3] = ([OFFSETS["human"], slot_y["human"], 0] - zoom["human"] * human_rotation.dot(shoulder_mid)
                              - zoom["human"] * np.r_[human_center, 0.0])
        line_place = lambda d, c: zoom["lines"] * (d - c) + np.array([OFFSETS["lines"], slot_y["lines"], 0])
        apply = lambda pose, pts: pts.dot(pose[:3, :3].T) + pose[:3, 3]
        sampler = S.make_mapper(human, dragon, dict(config, samples=n, weights=P.trapezoid(n)),
                                P.STARTUP, mode, simulation=True)
        lift = np.array([0, 0, LIFT])

        name = "replay_%s.mp4" % P.LABELS[mode].lower().replace(" ", "_")
        path = os.path.join(replay_dir, name)
        encoder = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
                                    "-s", "%dx%d" % (WIDTH, HEIGHT), "-r", str(FPS), "-i", "-",
                                    "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", path],
                                   stdin=subprocess.PIPE)
        grab = vtk.vtkWindowToImageFilter()
        grab.SetInput(window)
        grab.ReadFrontBufferOff()
        from vtk.util.numpy_support import vtk_to_numpy
        for segment, i, j, simulated in plan:
            if True:
                waiting = i > 0 and inputs_n[i] == inputs_n[i - 1]
                values = inputs_n[i]
                d_n, d_b = shape(cmd_n[i])[0], shape(cmd_b[j])[0]
                # Center both groups on the selected-N DRAGON centerline (the frame origin is at its root).
                center = frame_center(d_n, d_b)
                shift = np.diag([zoom["dragon"]] * 3 + [1.0])
                shift[:3, 3] = [OFFSETS["dragon"], slot_y["dragon"], 0] - zoom["dragon"] * center * length / 1000.0
                dragon_main.update(dict(zip(S.DRAGON_JOINTS, cmd_n[i])), shift.dot(fc(cmd_n[i])))
                dragon_ghost.update(dict(zip(S.DRAGON_JOINTS, cmd_b[j])), shift.dot(fc(cmd_b[j])))
                dracomancer.update(values, human_place)
                samples_dragon = dragon.centerlines(np.atleast_2d(cmd_n[i]), n, mapper.dragon_alignment, centered)[0]
                lines[0].update(line_place(mapper.human_shape(values), center))
                lines[1].update(line_place(d_n, center))
                lines[2].update(line_place(d_b, center))
                dots[0].update(line_place(sampler.human_shape(values), center) + 0.01)
                dots[1].update(line_place(samples_dragon, center) + 0.01)
                # Physical centerlines with the sample points over each robot.
                overlays[0][0].update(apply(shift, d_n * length / 1000.0) + lift)
                overlays[0][1].update(apply(shift, samples_dragon * length / 1000.0) + lift)
                body = mapper.human.points(values)
                overlays[1][0].update(apply(human_place, body) + lift)
                overlays[1][1].update(apply(human_place, resample(body, n)) + lift)
                gap = max(np.linalg.norm(d_n[e] - d_b[e]) for e in ends) * length
                status.SetInput("%s  |  random motion %d, segment %d  |  %s  |  free-end gap %.0f mm  |  "
                                "x%.1f speed (%.1f s simulated in %g s)"
                                % (P.LABELS[mode], r + 1, segment + 1,
                                   "waiting for DRAGON to settle" if waiting else "Dracomancer moving", gap,
                                   simulated / SEGMENT_SECONDS, simulated, SEGMENT_SECONDS))
                window.Render()
                grab.Modified()
                grab.Update()
                image = grab.GetOutput()
                pixels = vtk_to_numpy(image.GetPointData().GetScalars()).reshape(HEIGHT, WIDTH, -1)[::-1, :, :3]
                encoder.stdin.write(np.ascontiguousarray(pixels).tobytes())
        encoder.stdin.close()
        encoder.wait()
        outputs.append((path, r + 1, first + 1, min(first + segments, count), k + 1, worst[0] * length))
    return outputs


def main():
    args = parse_args()
    for path, run, a, b, k, gap in render(args.replay_dir, args.n, args.reference, args.segments, args.dragon_xacro,
                                         modes=args.modes):
        print("%s: random motion %d, segments %d-%d (largest settled free-end gap %.0f mm at segment %d)"
              % (path, run, a, b, gap, k))


if __name__ == "__main__":
    main()
