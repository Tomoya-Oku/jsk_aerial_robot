#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""Human-arm range of motion (ROM) mapped to Dracomancer CAD joints, and random motion.

The CAD zero pose is not the anatomical neutral pose (the elbow is ~42 deg
flexed) and joint_mapping in shape.yaml is uncalibrated, so the anatomical
neutral pose and the joint directions are estimated from the CAD geometry:

  body axes  : from the mount joint of urdf/dracomancer.urdf.xacro (world <- base_link
               rpy = (0, -pi/2, pi/2): CAD +X is up, CAD -Y is right, CAD -Z is
               forward); outward = shoulder-to-shoulder line
  neutral    : CAD angles of the hanging arm with a straight elbow, thumb up
               (wrist-flexion axis vertical with the elbow at 90 deg) and the
               hand in line with the forearm (staged least squares)
  anatomy    : humerus from the plane of elevation phi and elevation theta
               (CAD joint 1 has a near-vertical axis, so the shoulder does not
               map joint-by-joint); rotation = twist about the humerus relative
               to the swing from the hanging arm (0 = forearm forward with the
               elbow at 90 deg, + = external); elbow flexion in that plane;
               pronation = twist of the thumb direction about the forearm;
               wrist flexion/deviation rotate the neutral hand direction
  inverse kinematics : all seven CAD joints are solved together (least squares,
               multi-start) so that the humerus, forearm, wrist-flexion axis and
               hand directions meet these targets; joint axes are offset from
               the bone lines, so joints cannot be set one at a time.
  The palm side is not identifiable from the CAD points, so pronation and wrist
  ROMs are used symmetrically (the smaller side).

ROM (Japanese Orthopaedic Association / Japanese Association of Rehabilitation
Medicine reference ranges): shoulder flexion 180 / extension 50, abduction 180,
horizontal flexion 135 / extension 30, external 60 / internal 80 rotation,
elbow flexion 145 / extension 5, pronation 90 / supination 90, wrist flexion
90 / extension 70 (-> +-70), radial 25 / ulnar 55 deviation (-> +-25).
The shoulder limit is the piecewise-linear elevation limit theta_max(phi)
through these values (phi: -90 back, 0 lateral, 90 forward, 135 medial).
Joints are sampled independently, so body self-collision is not excluded.
"""

import numpy as np
from scipy.optimize import least_squares

from retarget import shape as S

# urdf/dracomancer.urdf.xacro joint "mount": world <- base_link rotation (world x right, y forward, z up).
MOUNT = S.rpy_matrix([0, -np.pi / 2, np.pi / 2])

# Shoulder elevation limit [deg] against the plane of elevation phi [deg].
ELEVATION_LIMIT = np.array([[-90, 50], [-30, 90], [0, 180], [90, 180], [135, 90]], float)
PLANE = np.radians([-90, 135])
# rotation (+external), elbow flexion, pronation, wrist flexion, wrist deviation [deg]
DISTAL_DEG = np.array([[-80, 60], [-5, 145], [-90, 90], [-70, 70], [-25, 25]], float)
DISTAL = np.radians(DISTAL_DEG)

# JOA/JARM reference ROM (2022), in HUMAN_COORDINATES order and with the
# calibrated clinical positive directions. These are per-coordinate limits.
DEVICE_ROM_DEG = np.array([
    [0., 180.], [-50., 180.], [-60., 80.], [-5., 145.],
    [-90., 90.], [-70., 90.], [-25., 55.],
])


def random_units(rng, t, dof, components, band):
    """Smooth random coordinates in [0, 1], using a weighted sum of sinusoids."""
    freq = rng.uniform(*band, size=(dof, components))
    phase = rng.uniform(0, 2 * np.pi, size=(dof, components))
    weight = rng.uniform(0.2, 1.0, size=(dof, components))
    weight /= weight.sum(1, keepdims=True)
    signal = np.einsum("dk,tdk->td", weight, np.sin(2 * np.pi * freq[None] * t[:, None, None] + phase[None]))
    return 0.5 + 0.5 * signal


def _unit(v):
    return v / np.linalg.norm(v)


def _rotation(axis, angle):
    axis = _unit(axis)
    skew = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * skew.dot(skew)


def elevation_limit(phi):
    return np.radians(np.interp(np.degrees(phi), ELEVATION_LIMIT[:, 0], ELEVATION_LIMIT[:, 1]))


class ArmCalibration:
    """Anatomical posture -> CAD joint angles for one arm.

    Anatomical vector: [phi, theta, rotation, elbow, pronation, wrist flex, wrist dev] [rad].
    """

    def __init__(self, model, config, side):
        human_points = config["human_points"] if side == "right" else config["left_human_points"]
        self.chain = S.HumanChain(model, dict(config, human_points=human_points, torso_point=[0, 0, 0]))
        self.model, self.names = model, self.chain.names
        other = S.HumanChain(model, dict(config, torso_point=[0, 0, 0], human_points=(
            config["left_human_points"] if side == "right" else config["human_points"])))
        zero = np.zeros(7)
        lateral = self.points(zero)[1] - other.points(dict(zip(other.names, zero)))[1]
        self.up = MOUNT.T.dot([0., 0., 1.])  # base_link +X
        self.forward = MOUNT.T.dot([0., 1., 0.])  # base_link -Z
        lateral -= lateral.dot(self.up) * self.up
        self.outward = _unit(lateral)
        self.zero, self.sign = np.zeros(7), np.ones(7)
        self._calibrate()

    def points(self, q):
        return self.chain.points(dict(zip(self.names, q)))

    def axis(self, q, index):
        """World direction of CAD joint `index` at configuration q."""
        joints = self.model.chain("base_link", self.model.joints[self.names[index]]["child"])
        pose = np.eye(4)
        for joint in joints:
            pose = pose.dot(joint["origin"])
            if joint is joints[-1]:
                return _unit(pose[:3, :3].dot(joint["axis"]))
            if joint["kind"] != "fixed":
                motion = np.eye(4)
                motion[:3, :3] = S.joint_rotation(joint, q[self.names.index(joint["name"])])
                pose = pose.dot(motion)

    def _solve(self, residual, q, indices):
        def wrapped(x):
            trial = q.copy()
            trial[indices] = x
            return residual(trial)
        result = q.copy()
        result[indices] = least_squares(wrapped, q[indices]).x
        return result

    def _direction(self, q, a, b):
        p = self.points(q)  # 0 torso, 1 shoulder, 2 elbow, 3 wrist, 4 hand
        return _unit(p[b] - p[a])

    def _sign(self, q, index, measure):
        plus, minus = q.copy(), q.copy()
        plus[index] += 1e-3
        minus[index] -= 1e-3
        return 1.0 if measure(plus) > measure(minus) else -1.0

    def _calibrate(self):
        self.rotation_sign = 1.0 if _rotation(-self.up, 0.1).dot(self.forward) @ self.outward > 0 else -1.0
        q = self._solve(lambda x: self._direction(x, 1, 2) + self.up, np.zeros(7), [0, 1])
        q = self._solve(lambda x: self._direction(x, 2, 3) - self._direction(x, 1, 2), q, [3])
        self.sign[3] = self._sign(q, 3, lambda x: -self._direction(x, 1, 2) @ self._direction(x, 2, 3))
        straight = q[3]
        q[3] = straight + self.sign[3] * np.pi / 2
        q = self._solve(lambda x: self._direction(x, 2, 3) - self.forward, q, [2])
        q = self._solve(lambda x: np.array([self.axis(x, 5) @ self.forward, self.axis(x, 5) @ self.outward]),
                        q, [4])
        q = self._solve(lambda x: self._direction(x, 3, 4) - self._direction(x, 2, 3), q, [5, 6])
        # Neutral hand direction in the forearm frame (forearm, thumb, side) at the 90 deg elbow.
        forearm = self._direction(q, 2, 3)
        thumb = _unit(np.cross(_unit(np.cross(self._direction(q, 1, 2), forearm)), forearm))
        hand = self._direction(q, 3, 4)
        self.hand_local = np.array([hand @ forearm, hand @ thumb, hand @ np.cross(forearm, thumb)])
        self.axis_sign = 1.0 if self.axis(q, 5) @ thumb > 0 else -1.0
        q[3] = straight
        self.zero = q
        # How close the device gets to the anatomical neutral (hanging, straight) pose.
        self.neutral_error = np.degrees(np.arccos(np.clip(-self._direction(q, 1, 2) @ self.up, -1, 1)))

    def humerus(self, phi, theta):
        lateral = np.cos(phi) * self.outward + np.sin(phi) * self.forward
        return np.cos(theta) * -self.up + np.sin(theta) * lateral

    def targets(self, anatomical):
        """Humerus, forearm, wrist-flexion axis and hand directions of an anatomical posture."""
        phi, theta, rotation, elbow, pronation, flexion, deviation = anatomical
        humerus = self.humerus(phi, theta)
        swing_axis = np.cross(-self.up, humerus)
        swing = np.eye(3) if np.linalg.norm(swing_axis) < 1e-9 else _rotation(swing_axis, theta)
        # External rotation turns the forearm outward: the twist sign is mirrored between arms.
        front = _rotation(humerus, self.rotation_sign * rotation).dot(swing.dot(self.forward))  # elbow at 90 deg
        forearm = np.cos(elbow) * humerus + np.sin(elbow) * front
        normal = _unit(np.cross(humerus, front))  # elbow flexion axis
        thumb = _rotation(forearm, pronation).dot(np.cross(normal, forearm))
        side = np.cross(forearm, thumb)
        hand = self.hand_local[0] * forearm + self.hand_local[1] * thumb + self.hand_local[2] * side
        hand = _rotation(thumb, flexion).dot(_rotation(side, deviation).dot(hand))
        return humerus, forearm, self.axis_sign * thumb, hand

    def residual(self, q, targets):
        humerus, forearm, axis, hand = targets
        return np.concatenate([self._direction(q, 1, 2) - humerus, self._direction(q, 2, 3) - forearm,
                               self.axis(q, 5) - axis, self._direction(q, 3, 4) - hand])

    def to_cad(self, anatomical, previous=None):
        """CAD angles by joint-space IK; `previous` warm-starts continuous motion.

        Returns (q, error) with error = largest direction error [deg].
        """
        targets = self.targets(anatomical)
        if previous is not None:
            # Continuous motion: follow the previous solution like the device would.
            q = least_squares(lambda x: self.residual(x, targets), np.asarray(previous, float)).x
            return q, self._error(q, targets)
        # Independent posture: multi-start over the near-vertical shoulder joint (continuous).
        starts = [self.zero + np.r_[k * np.pi / 2, np.zeros(6)] for k in range(4)]
        best, best_error = None, np.inf
        for start in starts:
            q = least_squares(lambda x: self.residual(x, targets), start).x
            error = self._error(q, targets)
            if error < best_error:
                best, best_error = q, error
            if best_error < 1.0:
                break
        return best, best_error

    def _error(self, q, targets):
        r = self.residual(q, targets).reshape(4, 3)
        return np.degrees(2 * np.arcsin(np.clip(np.linalg.norm(r, axis=1).max() / 2, 0, 1)))

    def report(self):
        return ["neutral (hanging) humerus reached within %.1f deg" % self.neutral_error] + [
            "%s: zero %+.1f deg, sign %+d" % (name, np.degrees(self.zero[i]), self.sign[i])
            for i, name in ((3, "elbow"), (4, "pronation"), (5, "wrist flexion"), (6, "wrist deviation"))]


class ArmMotion:
    """Random postures and smooth random motion inside the anatomical ROM."""

    def __init__(self, model, config, mode):
        self.sides = ["right"] if mode == "shape" else ["left", "right"]  # BimanualHumanChain order
        self.arms = {side: ArmCalibration(model, config, side) for side in self.sides}
        self.names = [name for side in self.sides for name in self.arms[side].names]
        self.errors = []  # IK direction errors [deg] of every generated arm posture

    @staticmethod
    def _anatomical(unit):
        """unit (..., 7) in [0, 1] -> anatomical angles inside the ROM."""
        phi = PLANE[0] + unit[..., 0] * (PLANE[1] - PLANE[0])
        theta = unit[..., 1] * elevation_limit(phi)
        distal = DISTAL[:, 0] + unit[..., 2:] * (DISTAL[:, 1] - DISTAL[:, 0])
        return np.concatenate([phi[..., None], theta[..., None], distal], axis=-1)

    def _cad(self, unit):
        """unit (samples, 7 * sides) -> list of CAD joint dicts (IK warm-started along the rows)."""
        rows, previous = [], {side: None for side in self.sides}
        for sample in unit:
            row = []
            for i, side in enumerate(self.sides):
                q, error = self.arms[side].to_cad(self._anatomical(sample[7 * i:7 * (i + 1)]), previous[side])
                previous[side] = q
                row.append(q)
                self.errors.append(error)
            rows.append(dict(zip(self.names, np.concatenate(row))))
        return rows

    def postures(self, rng, count):
        # Independent postures: no warm start between rows.
        return [self._cad(row[None])[0] for row in rng.uniform(0, 1, size=(count, 7 * len(self.sides)))]

    def trajectory(self, rng, duration, rate=10.0, components=4, band=(0.02, 0.2)):
        """Smooth random motion: sum of random sinusoids (band [Hz]) mapped into the ROM."""
        t = np.arange(0, duration, 1.0 / rate)
        return t, self._cad(random_units(rng, t, len(self.names), components, band))


class DeviceMotion:
    """Apply clinical ROM directly to the signed device coordinates used in this study."""

    def __init__(self, model, config, mode):
        self.coordinates = S.HumanCoordinates(model, config["joint_mapping"], mode == "dual_shape")
        self.names = self.coordinates.names
        self.lower, self.upper = np.tile(np.radians(DEVICE_ROM_DEG), (len(self.names) // 7, 1)).T

    def _device_angles(self, angles):
        urdf = self.coordinates.zero + angles / self.coordinates.scale
        return [dict(zip(self.names, row)) for row in urdf]

    def postures(self, rng, count):
        """Independent static inputs using the same signed ROM as the flight inputs."""
        angles = rng.uniform(self.lower, self.upper, size=(count, len(self.names)))
        return self._device_angles(angles)

    def trajectory(self, rng, duration, rate=10.0, components=4, band=(0.02, 0.2)):
        t = np.arange(0, duration, 1.0 / rate)
        unit = random_units(rng, t, len(self.names), components, band)
        angles = self.lower + unit * (self.upper - self.lower)
        # Ease from the standing reference into the random motion over 2 s.
        angles *= (0.5 - 0.5 * np.cos(np.pi * np.minimum(t / 2.0, 1.0)))[:, None]
        return t, self._device_angles(angles)
