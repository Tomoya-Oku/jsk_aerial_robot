#!/usr/bin/env python3
"""URDF centerlines and bounded shape retargeting (no ROS dependency).

All FK is in a fixed mounting frame. Alignment is a calibration constant;
in particular it never cancels a moving shoulder rotation.

Python parses the URDF and validates the configuration; the per-cycle FK,
centerline sampling, shape solve and mapping Jacobian run in the C++
module retarget._kernel (src/kinematics/retarget.cpp).
"""
import xml.etree.ElementTree as ET

import numpy as np

from . import _kernel
# Re-exported: callers import rotation helpers from this module as well.
from .pose import rotation, rpy_matrix  # noqa: F401

DRAGON_JOINTS = ["joint%d_%s" % (i, axis)
                 for i in range(1, 4) for axis in ("pitch", "yaw")]


def vector(value, size):
    result = np.asarray(value, dtype=float)
    if result.shape != (size,) or not np.all(np.isfinite(result)):
        raise ValueError("expected %d finite values" % size)
    return result


def finite_jacobian(function, position, step=1e-6):
    """Differentiate the actual mapping, including its angle saturation.

    At a nonsmooth switching boundary this gives the symmetric derivative.
    Callers must freeze neutral references and other mapping state first.
    """
    position = np.asarray(position, dtype=float)
    if position.ndim != 1 or not np.all(np.isfinite(position)):
        raise ValueError("position must be a finite vector")
    if not np.isfinite(step) or step <= 0:
        raise ValueError("step must be positive and finite")
    base = np.asarray(function(position.copy()), dtype=float)
    if base.ndim != 1 or not np.all(np.isfinite(base)):
        raise ValueError("mapping must return a finite vector")
    result = np.empty((base.size, position.size))
    for column in range(position.size):
        plus, minus = position.copy(), position.copy()
        plus[column] += step
        minus[column] -= step
        high = np.asarray(function(plus), dtype=float)
        low = np.asarray(function(minus), dtype=float)
        if high.shape != base.shape or low.shape != base.shape:
            raise ValueError("mapping output size changed")
        result[:, column] = (high - low) / (2.0 * step)
    if not np.all(np.isfinite(result)):
        raise ValueError("mapping derivative is not finite")
    return result


def transform(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    result = np.eye(4)
    result[:3, :3] = rpy_matrix(rpy)
    result[:3, 3] = vector(xyz, 3)
    return result


class UrdfModel:
    """Small strict FK for fixed/revolute/continuous URDF trees."""

    def __init__(self, xml):
        self.xml = xml
        root = ET.fromstring(xml)
        self.links = {link.get("name") for link in root.findall("link")}
        self.joints = {}
        self.parents = {}
        for node in root.findall("joint"):
            name, kind = node.get("name"), node.get("type")
            origin, axis, limit = node.find("origin"), node.find("axis"), node.find("limit")
            xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()] if origin is not None else [0]*3
            rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()] if origin is not None else [0]*3
            joint = dict(name=name, kind=kind, parent=node.find("parent").get("link"),
                         child=node.find("child").get("link"), origin=transform(xyz, rpy),
                         axis=vector([float(v) for v in axis.get("xyz").split()], 3)
                         if axis is not None else np.array([1., 0., 0.]), limit=limit)
            axis_norm = np.linalg.norm(joint["axis"])
            if axis_norm < 1e-12:
                raise ValueError("zero URDF joint axis")
            x, y, z = joint["axis"] / axis_norm
            joint["skew"] = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
            joint["skew2"] = joint["skew"].dot(joint["skew"])
            self.joints[name] = joint
            self.parents[joint["child"]] = joint
        roots = self.links - self.parents.keys()
        if len(roots) != 1:
            raise ValueError("one URDF root required")
        self.root = roots.pop()

    def chain(self, base, tip):
        chain, seen = [], set()
        while tip != base:
            if tip in seen or tip not in self.parents:
                raise ValueError("no URDF chain from %s to %s" % (base, tip))
            seen.add(tip)
            joint = self.parents[tip]
            chain.append(joint)
            tip = joint["parent"]
        return chain[::-1]

    def limits(self, names):
        lower, upper, velocity = [], [], []
        for name in names:
            joint = self.joints[name]
            limit = joint["limit"]
            if joint["kind"] != "revolute" or limit is None:
                raise ValueError("bounded revolute joint required: " + name)
            lower.append(float(limit.get("lower")))
            upper.append(float(limit.get("upper")))
            velocity.append(float(limit.get("velocity")))
        lower, upper, velocity = (vector(v, len(names)) for v in (lower, upper, velocity))
        if np.any(lower >= upper) or np.any(velocity <= 0):
            raise ValueError("invalid URDF joint limits")
        return lower, upper, velocity


def joint_rotation(joint, angle):
    # The axis skew matrices are constant URDF geometry, reused by all FD calls.
    return np.eye(3) + np.sin(angle)*joint["skew"] + (1-np.cos(angle))*joint["skew2"]


def pack_chain(chain, names):
    """Pack a serial chain for the C++ kernel; movable joints index into `names`."""
    fields = []
    for joint in chain:
        if joint['kind'] == 'fixed':
            index = -1
        elif joint['kind'] in ('continuous', 'revolute') and joint['name'] in names:
            index = names.index(joint['name'])
        else:
            return None
        pose = joint['origin']
        axis = joint['axis'] / np.linalg.norm(joint['axis'])
        fields.append(np.r_[pose[:3, :3].ravel(), pose[:3, 3], axis, index])
    return np.asarray(fields, dtype=float).reshape(-1, 16)


def joint_bounds(model, names):
    """Per-joint input limits; continuous or unlimited joints are unbounded."""
    lower, upper = np.full(len(names), -np.inf), np.full(len(names), np.inf)
    for i, name in enumerate(names):
        joint = model.joints[name]
        if joint['kind'] == 'revolute' and joint['limit'] is not None:
            lower[i], upper[i] = float(joint['limit'].get('lower')), float(joint['limit'].get('upper'))
    return lower, upper


class HumanChain:
    def __init__(self, model, config):
        self.model = model
        self.base = config["human_base"]
        self.nodes = config["human_points"]
        self.torso = vector(config.get("torso_point", []), 3)
        self.required = set()
        if len(self.nodes) != 4:
            raise ValueError("shoulder/elbow/wrist/hand points required")
        for node in self.nodes:
            vector(node["xyz"], 3)
            self.required.update(j["name"] for j in model.chain(self.base, node["link"])
                                 if j["kind"] != "fixed")
        if len(self.required) != 7:
            raise ValueError("human centerline must use seven URDF joints")
        self.names = [j['name'] for j in model.chain(self.base, self.nodes[-1]['link']) if j['kind'] != 'fixed']
        if set(self.names) != self.required:
            raise ValueError("human centerline nodes must lie on one arm chain")
        self.native = self.native_shape(np.eye(3), 2)

    def arm_nodes(self, names):
        nodes = []
        for node in self.nodes:
            packed = pack_chain(self.model.chain(self.base, node["link"]), names)
            if packed is None:
                raise ValueError("unsupported URDF joint type")
            nodes.append((packed, vector(node["xyz"], 3)))
        return nodes

    def native_shape(self, alignment, samples):
        lower, upper = joint_bounds(self.model, self.names)
        return _kernel.HumanShape([self.arm_nodes(self.names)], self.torso, lower, upper, alignment, samples)

    def q(self, values):
        return vector([values[name] for name in self.names], len(self.names))  # missing names are errors

    def points(self, values):
        return self.native.points(self.q(values))


class DragonChain:
    """Physical polyline including pitch/yaw spacers, rooted at link4 tail.

    The old shape_task FK inverts the link1->link4 *tip* transform but skips
    spacer corners in its point list. Here every straight segment comes from
    URDF and the reversed traversal keeps the true pitch/yaw order and signs.
    """
    def __init__(self, model, tail):
        self.model = model
        self.tail = np.ascontiguousarray(vector(tail, 3))
        self.chain = model.chain("link1", "link4")
        if [j["name"] for j in self.chain if j["kind"] != "fixed"] != DRAGON_JOINTS:
            raise ValueError("unexpected DRAGON joint order")
        self.lower, self.upper, self.velocity = model.limits(DRAGON_JOINTS)
        chain = pack_chain(self.chain, DRAGON_JOINTS)
        try:
            frames = tuple(pack_chain(model.chain('link1', link), DRAGON_JOINTS) for link in ('fc', 'inter_joint2'))
        except ValueError:
            frames = (None, None)
        # Centered (bimanual) shapes need both frames; single-arm shapes do not.
        frames = frames if all(frame is not None for frame in frames) else None
        self.native = _kernel.DragonShape(chain, frames, self.tail, self.lower, self.upper)

    def centerlines(self, angles, samples, alignment, centered):
        angles = np.ascontiguousarray(angles, dtype=float)
        if angles.ndim != 2 or angles.shape[1] != 6 or not np.all(np.isfinite(angles)):
            raise ValueError("invalid joint angle batch")
        if centered and (np.any(angles < self.lower - 1e-8) or np.any(angles > self.upper + 1e-8)):
            raise ValueError("input joint outside URDF limits")
        if not len(angles):
            return np.empty((0, samples, 3))
        return self.native.centerlines(angles, int(samples), np.asarray(alignment, dtype=float), centered)

    def points(self, q):
        """Display polyline (link4-tail frame); the controllers use centerlines()."""
        q = vector(q, 6)
        pose, points = np.eye(4), [np.zeros(3)]
        for joint in self.chain:
            pose = pose.dot(joint["origin"])
            if np.linalg.norm(pose[:3, 3] - points[-1]) > 1e-10:
                points.append(pose[:3, 3].copy())
            if joint["kind"] != "fixed":
                motion = np.eye(4)
                motion[:3, :3] = joint_rotation(joint, q[DRAGON_JOINTS.index(joint["name"])])
                pose = pose.dot(motion)
        root = pose.copy()
        root[:3, 3] += pose[:3, :3].dot(self.tail)
        points.append(root[:3, 3].copy())
        return (np.asarray(points[::-1]) - root[:3, 3]).dot(root[:3, :3])

def limit_step(current, target, velocity, dt, max_step):
    """Limit each axis using elapsed time; no accumulated catch-up motion."""
    vectors = [np.ascontiguousarray(v, dtype=float) for v in (current, target, velocity)]
    return np.asarray(_kernel.limit_step(*vectors, dt, max_step))


class ShapeMapper:
    is_shape = True
    def __init__(self, human, dragon, config, rest):
        self.human, self.dragon, self.config = human, dragon, config
        self.centered = isinstance(human, BimanualHumanChain)
        self.samples = int(config.get("samples", 20))
        self.weights = vector(config.get("weights", [1.] * self.samples), self.samples)
        if np.any(self.weights < 0) or self.weights.sum() <= 0:
            raise ValueError("invalid shape weights")
        self.sqrt_w = np.sqrt(np.repeat(self.weights / self.weights.sum(), 3))
        self.rest = vector(config.get("rest", rest), 6)
        # Bimanual shapes read their own alignment so that one YAML serves both
        # single- and dual-arm modes; configs without it keep human_alignment.
        key = "dual_human_alignment" if self.centered and "dual_human_alignment" in config else "human_alignment"
        self.human_alignment = rpy_matrix(config.get(key, [0, 0, 0]))
        self.dragon_alignment = rpy_matrix(config.get("dragon_alignment", [0, 0, 0]))
        self.lam, self.rho = float(config.get("continuity", 0.002)), float(config.get("rest_weight", 0.0002))
        self.iterations = int(config.get("max_iterations", 4))
        self.budget = float(config.get("time_budget", 0.020))
        self.epsilon = float(config.get("difference_step", 1e-5))
        self.damping = float(config.get("damping", 1e-5))
        self.tolerance = float(config.get("tolerance", 1e-6))
        if (not np.all(np.isfinite([self.lam, self.rho, self.budget, self.epsilon, self.damping, self.tolerance]))
                or min(self.lam, self.rho) < 0 or min(self.budget, self.epsilon, self.damping, self.tolerance) <= 0
                or self.iterations < 1 or self.samples < 2):
            raise ValueError("invalid solver configuration")
        if np.any(self.rest < dragon.lower) or np.any(self.rest > dragon.upper):
            raise ValueError("rest pose outside DRAGON limits")

        # Per-cycle solve and Jacobian run natively with the validated settings.
        self.native = _kernel.ShapeMapping(
            human.native_shape(self.human_alignment, self.samples), dragon.native, self.samples,
            self.dragon_alignment, self.sqrt_w, self.rest, self.lam, self.rho, self.damping,
            self.epsilon, self.tolerance, self.budget, self.iterations)

    def dragon_shape(self, q):
        return self.native.dragon_shape(vector(q, 6))

    def human_shape(self, values):
        return self.native.human_shape(self.human.q(values))

    def solve(self, target, previous, initial=None):
        """eq:shape-retargeting; over-budget results return the previous command."""
        target = np.asarray(target, dtype=float)
        if target.shape != (self.samples, 3) or not np.all(np.isfinite(target)):
            raise ValueError("invalid target shape")
        return self.native.solve(target, vector(previous, 6), None if initial is None else vector(initial, 6))

    def mapping_jacobian(self, values, previous, nominal=None):
        """Freeze history/rest and warm-start both perturbations at one branch."""
        return self.native.mapping_jacobian(self.human.q(values), vector(previous, 6),
                                            None if nominal is None else vector(nominal, 6))


class BimanualHumanChain:
    """Bimanual centerline: right hand -> shoulders -> left hand.

    The right hand meets the link4 tail, i.e. DRAGON's +x (link3/link4) side
    in FC axes. The centered points are mirrored across the sagittal plane
    (base_link y) before the alignment rotation, so this equals the former
    left-hand-first map (eq:bimanual-centerline) applied to the operator's
    left-right mirrored posture: symmetric postures give the same DRAGON
    shape, and each arm now drives the opposite DRAGON half.
    """
    # Sagittal mirror in base_link (y: operator's left).
    MIRROR = np.diag([1., -1., 1.])

    def __init__(self, model, config):
        right_config = dict(config, torso_point=[0, 0, 0])
        left_config = dict(right_config, human_points=config['left_human_points'])
        self.left, self.right = HumanChain(model, left_config), HumanChain(model, right_config)
        self.base = self.right.base
        self.required = self.left.required | self.right.required
        self.names = [f'{side}_joint_{i}' for side in ('left', 'right') for i in range(1, 8)]
        if len(self.required) != 14 or set(self.names) != self.required:
            raise ValueError('fourteen CAD arm joints required')
        self.model = model
        self.native = self.native_shape(np.eye(3), 2)

    def native_shape(self, alignment, samples):
        lower, upper = joint_bounds(self.model, self.names)
        # The kernel reverses the first arm: right hand -> right shoulder, then left shoulder -> left hand.
        arms = [self.right.arm_nodes(self.names), self.left.arm_nodes(self.names)]
        return _kernel.HumanShape(arms, np.zeros(3), lower, upper, np.asarray(alignment).dot(self.MIRROR), samples)

    def q(self, values):
        return vector([values[name] for name in self.names], len(self.names))

    def points(self, values):
        return self.native.points(self.q(values))

    def body(self, values):
        points = self.points(values)
        return .5*(points[3]+points[4])


HUMAN_COORDINATES = ('shoulder_abd', 'shoulder_flex', 'shoulder_rot',
                     'elbow_flex', 'forearm_pron', 'wrist_flex', 'wrist_dev')


class HumanCoordinates:
    """Explicit CAD-to-anatomical calibration; bimanual order is left, right."""
    def __init__(self, model, config, bimanual=False):
        self.sides = ('left', 'right') if bimanual else ('right',)
        self.names, self.zero, self.scale, self.neutral = [], [], [], []
        for side in self.sides:
            arm = config.get(side, {})
            names = arm.get('names', [f'{side}_joint_{i}' for i in range(1, 8)])
            if len(names) != 7 or len(set(names)) != 7 or any(n not in model.joints for n in names):
                raise ValueError('seven distinct CAD joints required per arm')
            scale = vector(arm.get('scale', [1.]*7), 7)
            if np.any(scale == 0):
                raise ValueError('anatomical coordinate scales must be nonzero')
            self.names.extend(names)
            self.zero.extend(vector(arm.get('zero', [0.]*7), 7))
            self.scale.extend(scale)
            self.neutral.extend(vector(arm.get('neutral', [0.]*7), 7))
        self.zero, self.scale, self.neutral = map(np.asarray, (self.zero, self.scale, self.neutral))
        self.required = set(self.names)
        if len(self.required) != len(self.names):
            raise ValueError('left and right coordinate names must be distinct')

    def values(self, positions):
        return self.scale * (vector([positions[n] for n in self.names], len(self.names)) - self.zero)


class JointMapper:
    """eq:legacy-wrist/elbow/shoulder and eq:bimanual-direct-map."""
    is_shape = False

    def __init__(self, model, dragon, config, rest, bimanual=False):
        cfg = config.get('joint_mapping', {})
        self.human = HumanCoordinates(model, cfg, bimanual)
        self.dragon, self.bimanual = dragon, bimanual
        self.rest = vector(config.get('rest', rest), 6)
        self.budget = float(config.get('time_budget', .02))
        self.single_gains = vector(cfg.get('single_gains', [1.]*5), 5)
        self.gains = {side: {part: vector(cfg.get(side, {}).get(part, [1., 1.]), 2)
                            for part in ('elbow_gain', 'shoulder_gain')} for side in ('left', 'right')}
        if not np.isfinite(self.budget) or self.budget <= 0:
            raise ValueError('mapping time budget must be positive')
        if np.any(self.rest < dragon.lower) or np.any(self.rest > dragon.upper):
            raise ValueError('rest outside robot limits')

    @staticmethod
    def elbow(angle, shoulder_rotation):
        alpha = np.clip(shoulder_rotation, -np.pi/2, np.pi/2)
        return angle * np.array([alpha/(np.pi/2), 1.-abs(alpha)/(np.pi/2)])

    def reference(self, q):
        q = vector(q, len(self.human.names))
        if not self.bimanual:
            abd, flex, rot, elbow, pron, wrist_flex, wrist_dev = q
            wf, wd, ef, sf, sa = self.single_gains
            alpha = np.clip(rot, -np.pi/2, np.pi/2) + np.clip(pron, -np.pi/2, np.pi/2)
            wrist = np.array([[np.cos(alpha), -np.sin(alpha)], [np.sin(alpha), np.cos(alpha)]]) @ [wf*wrist_flex, wd*wrist_dev]
            candidate = np.r_[wrist, self.elbow(ef*elbow, rot), sf*flex, sa*abd]
        else:
            left, right = q[:7], q[7:]
            dl, dr = left-self.human.neutral[:7], right-self.human.neutral[7:]
            candidate = self.rest.copy()
            # Same sides as dual_shape: the right arm drives the link3/link4
            # (+x) half and the left arm the link1/link2 half. This is the
            # former map with the arms swapped, so symmetric postures agree.
            candidate[:2] += self.gains['left']['elbow_gain'] * self.elbow(dl[3], left[2])
            candidate[4:] += self.gains['right']['elbow_gain'] * self.elbow(dr[3], right[2])
            candidate[2:4] += (self.gains['left']['shoulder_gain'] * dl[[1, 0]]
                               - self.gains['right']['shoulder_gain'] * dr[[1, 0]])
        return np.clip(candidate, self.dragon.lower, self.dragon.upper)

    def human_shape(self, values):
        return self.human.values(values)

    def solve(self, target, previous):
        return dict(q=self.reference(target), ok=True, status='success', iterations=0)

    def mapping_jacobian(self, values, previous, nominal=None):
        # Differentiate the saturated map in calibrated anatomical coordinates.
        return finite_jacobian(self.reference, self.human.values(values))


def make_mapper(human, dragon, config, rest, mode, *, simulation):
    """Build the same mapping for shape commands and their force feedback."""
    dual = mode.startswith('dual_')
    if mode in ('joint', 'dual_joint'):
        if config.get('joint_mapping', {}).get('calibrated') is not True and not simulation:
            raise ValueError('joint mapping requires anatomical calibration outside simulation')
        return JointMapper(human, dragon, config, rest, dual)
    chain = BimanualHumanChain(human, config) if dual else HumanChain(human, config)
    return ShapeMapper(chain, dragon, config, rest)
