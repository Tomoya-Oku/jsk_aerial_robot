#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""Choose the shape-retargeting sample count N (static evaluation).

Offline (no ROS master): uses the built retarget._kernel and the URDFs.
Representative postures are random postures inside the human-arm range of
motion (arm_motion.py: anatomical ROM mapped to the CAD joints by inverse
kinematics); uniform CAD-joint postures in [-pi, pi] are kept for comparison.
The ROM postures are also written to static_postures.bag.

For each Dracomancer posture the Dracomancer centerline is fed to the
solver with N samples (q_N) and with a dense reference grid (q_ref, N_REF
samples ~ continuous). Start pose, previous command and regularization rest
pose all equal the control_shape startup pose [0, pi/2] * 3. q_N starts from
q_ref so that only the discretization effect is measured.

Metrics (DRAGON centerlines are length-normalized; mm uses the DRAGON
centerline length):
  shift  : RMS distance between the DRAGON centerlines at q_N and q_ref on the
           dense grid (trapezoid weights) [% of length]  <- primary metric
  end    : displacement of the DRAGON free end(s) (single arm: the hand end;
           both arms: the larger of the two ends) [% of length]
  dq     : max_i |q_N - q_ref| [deg]
  ratio  : 100 * E(q_N) / E(q_ref), E = Dracomancer-DRAGON RMSE on the dense
           grid (auxiliary); NaN when E(q_ref) < 1e-6
  dJ     : J_ref(q_N) - J_ref(q_ref), J_ref = dense shape cost + continuity +
           rest terms (>= 0 when q_ref is the local optimum)

The reference is re-solved from several starts and polished from any q_N
that has a lower J_ref, so dJ < 0 only remains if polishing fails.
N is accepted when the 95th percentile of `shift` stays within the tolerance
for that N and every larger scanned N.

  ./plot_samples.py [--postures 500] [--tolerance 1.0]
"""

import argparse
import csv
import os
import subprocess

import numpy as np
import yaml

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import arm_motion as A
from output import figure_dir
from retarget import shape as S


ROBOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
ROBOTS = os.path.dirname(ROBOT)
SAMPLES = list(range(2, 51))
MODES = ["shape", "dual_shape"]
# Thesis labels: no internal mode names.
LABELS = {"shape": "Single arm", "dual_shape": "Both arms"}
COLORS = {"shape": "tab:blue", "dual_shape": "tab:red"}
# control_shape.py default ~startup_pose: initial, previous and rest pose.
STARTUP = np.array([0, np.pi / 2] * 3)
# Bag topics per arm configuration (the device publishes /dracomancer/joint_states).
TOPICS = {"shape": "/single_arm", "dual_shape": "/both_arms"}
METRICS = ["shift", "end", "dq", "ratio", "dJ"]


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--postures", type=int, default=500, help="postures per mode and set")
    parser.add_argument("--tolerance", type=float, default=1.0,
                        help="allowed p95 centerline shift [%% of length]")
    parser.add_argument("--reference", type=int, default=1000, help="reference sample count")
    parser.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2],
                        help="seeds of the uniform-posture sets")
    parser.add_argument("--dragon-xacro", default=os.path.join(
        ROBOTS, "dragon", "robots", "quad", "v1_5_202601.urdf.xacro"))
    parser.add_argument("-o", "--out-dir", default=None,
                        help="output directory (default: new dated folder in figures/)")
    parser.add_argument("--formats", nargs="+", default=["png", "svg"],
                        choices=["png", "svg", "pdf"], help="figure formats")
    return parser.parse_args()


def trapezoid(n):
    return [0.5] + [1.0] * (n - 2) + [0.5]


def load_models(dragon_xacro):
    config = yaml.safe_load(open(os.path.join(ROBOT, "config", "control", "shape.yaml")))["shape"]
    # Same torso origin as teleop.launch sets for the single-arm shape mode.
    config = dict(config, torso_point=[0, 0, 0])
    human = S.UrdfModel(open(os.path.join(ROBOT, "urdf", "dracomancer.urdf")).read())
    dragon_xml = subprocess.run(["xacro", dragon_xacro], capture_output=True, check=True, text=True).stdout
    dragon = S.DragonChain(S.UrdfModel(dragon_xml), config["dragon_tail"])
    return config, human, dragon


def dragon_length_mm(dragon):
    points = dragon.points(np.zeros(6))
    return 1e3 * np.linalg.norm(np.diff(points, axis=0), axis=1).sum()


def write_bag(path, streams):
    """streams: {topic: (times [s], [ {joint: value} ])} -> sensor_msgs/JointState bag."""
    import rosbag
    import rospy
    from sensor_msgs.msg import JointState
    with rosbag.Bag(path, "w") as bag:
        for topic, (times, rows) in streams.items():
            for t, row in zip(times, rows):
                stamp = rospy.Time.from_sec(1.0 + t)  # bag times must be positive
                msg = JointState(name=list(row), position=[float(v) for v in row.values()])
                msg.header.stamp = stamp
                bag.write(topic, msg, stamp)
    return path


def postures(mode, names, source, rng, count, motion):
    """Joint dictionaries: 'rom' = human-arm ROM (arm_motion), 'uniform' = CAD joints in [-pi, pi]."""
    if source == "rom":
        return motion.postures(rng, count)
    q = rng.uniform(-np.pi, np.pi, size=(count, len(names)))
    return [dict(zip(names, row)) for row in q]


class Evaluator:
    """Solvers and dense-grid metrics for one arm configuration."""

    def __init__(self, config, human, dragon, mode, reference, *, max_iterations=2000):
        self.mode = mode
        self.lam, self.rho = float(config["continuity"]), float(config["rest_weight"])
        self.config, self.human, self.dragon = config, human, dragon
        # Converged solves: tight tolerance and a generous iteration budget.
        self.max_iterations = max_iterations
        self.ref = self.mapper(reference)
        self.maps = {n: self.mapper(n) for n in SAMPLES}
        self.names = self.ref.human.names

    def mapper(self, n, weights=None):
        cfg = dict(self.config, samples=n, weights=weights or trapezoid(n),
                   max_iterations=self.max_iterations, time_budget=30.0, tolerance=1e-12)
        return S.make_mapper(self.human, self.dragon, cfg, STARTUP, self.mode, simulation=True)

    def cost(self, q, target):
        """Dense objective J_ref (shape + continuity + rest), previous = rest = STARTUP."""
        residual = (self.ref.dragon_shape(q) - target).ravel() * self.ref.sqrt_w
        return residual @ residual + (self.lam + self.rho) * np.sum((q - STARTUP) ** 2)

    def solve(self, mapper, target, initial):
        result = mapper.solve(target, STARTUP, initial)
        status = "timeout" if not result["ok"] else (
            "max_iterations" if result["iterations"] >= self.max_iterations else "converged")
        return np.asarray(result["q"]), status

    def reference(self, target, extra=()):
        """Best J_ref over several starts (startup, zero, re-solve, given candidates)."""
        starts = [STARTUP, np.clip(np.zeros(6), self.dragon.lower, self.dragon.upper)] + list(extra)
        best, best_cost, statuses = None, np.inf, []
        for start in starts:
            q, status = self.solve(self.ref, target, start)
            q, status = self.solve(self.ref, target, q)  # restart from its own result
            statuses.append(status)
            if self.cost(q, target) < best_cost:
                best, best_cost = q, self.cost(q, target)
        return best, statuses

    def metrics(self, q_n, q_ref, target):
        d_n, d_ref = self.ref.dragon_shape(q_n), self.ref.dragon_shape(q_ref)
        weights = self.ref.sqrt_w[::3] ** 2
        shift = np.sqrt((((d_n - d_ref) ** 2).sum(1) * weights).sum())
        ends = [-1] if self.mode == "shape" else [0, -1]
        end = max(np.linalg.norm(d_n[i] - d_ref[i]) for i in ends)
        rmse = lambda d: np.sqrt((((d - target) ** 2).sum(1) * weights).sum())
        e_ref = rmse(d_ref)
        e_n = rmse(d_n)
        ratio = 100 * e_n / e_ref if e_ref > 1e-6 else np.nan
        return dict(shift=100 * shift, end=100 * end, dq=np.degrees(np.abs(q_n - q_ref).max()),
                    ratio=ratio, dJ=self.cost(q_n, target) - self.cost(q_ref, target), fit=100 * e_n)

    def evaluate(self, values_list, *, record=False):
        """Per-posture metrics for every N, with reference polishing."""
        fields = METRICS + (["fit", "solve_ms", "iterations", "ok"] if record else [])
        out = {m: np.full((len(values_list), len(SAMPLES)), np.nan) for m in fields}
        if record:
            out["q"] = np.empty((len(values_list), len(SAMPLES), 6))
            out["q_ref"] = np.empty((len(values_list), 6))
        stats = dict(polished=0, dJ_negative=0, ratio_undefined=0, status={})
        for p, values in enumerate(values_list):
            target = self.ref.human_shape(values)
            q_ref, statuses = self.reference(target)
            for attempt in range(4):
                # Each N starts at the same dense solution, including after
                # the last reference refinement. Never carry q between poses.
                solves = [m.solve(m.human_shape(values), STARTUP, q_ref) for m in self.maps.values()]
                q_ns = [result["q"] for result in solves]
                if attempt == 3:
                    break
                costs = [self.cost(q, target) for q in q_ns]
                if min(costs) >= self.cost(q_ref, target) - 1e-12:
                    break
                # A cheaper q_N means q_ref was not the local optimum: polish from it.
                candidate, more = self.reference(target, [q_ns[int(np.argmin(costs))]])
                statuses += more
                if self.cost(candidate, target) >= self.cost(q_ref, target):
                    break
                q_ref = candidate
                stats["polished"] += 1
            for status in statuses:
                stats["status"][status] = stats["status"].get(status, 0) + 1
            if record:
                out["q_ref"][p] = q_ref
                out["q"][p] = q_ns
                out["solve_ms"][p] = [1e3 * r["seconds"] for r in solves]
                out["iterations"][p] = [r["iterations"] for r in solves]
                out["ok"][p] = [r["ok"] and r["iterations"] < self.max_iterations for r in solves]
            for j, q_n in enumerate(q_ns):
                for name, value in self.metrics(q_n, q_ref, target).items():
                    if name in out:
                        out[name][p, j] = value
            stats["dJ_negative"] += int(np.any(out["dJ"][p] < -1e-12))
            stats["ratio_undefined"] += int(np.isnan(out["ratio"][p, 0]))
        return out, stats

    def grid_check(self, values_list, dense):
        """Shift between the N_REF and a finer reference solution [% of length]."""
        finer = self.mapper(dense)
        shifts = []
        for values in values_list:
            target = self.ref.human_shape(values)
            q_ref, _ = self.reference(target)
            q_fine, _ = self.solve(finer, finer.human_shape(values), q_ref)
            shifts.append(self.metrics(q_fine, q_ref, target)["shift"])
        return np.asarray(shifts)

    def weight_check(self, values_list, n=20):
        """Free-end error to the Dracomancer target: uniform vs trapezoid weights."""
        uniform, trapezoidal = self.mapper(n, [1.0] * n), self.maps[n]
        ends = [-1] if self.mode == "shape" else [0, -1]
        result = {"uniform": [], "trapezoid": []}
        for values in values_list:
            target = self.ref.human_shape(values)
            q_ref, _ = self.reference(target)
            for name, m in (("uniform", uniform), ("trapezoid", trapezoidal)):
                q, _ = self.solve(m, m.human_shape(values), q_ref)
                d = self.ref.dragon_shape(q)
                result[name].append(100 * max(np.linalg.norm(d[i] - target[i]) for i in ends))
        return {k: np.asarray(v) for k, v in result.items()}


def direction_check(evaluator, values_list, step=0.02):
    """Single arm: DRAGON free-end response to moving the hand up / right [m] (world axes of the mount)."""
    result = {"z": [], "y": []}
    # World up / right in base_link (urdf/dracomancer.urdf.xacro mount joint).
    axes = {"z": A.MOUNT.T.dot([0, 0, 1.0]), "y": A.MOUNT.T.dot([1.0, 0, 0])}
    names = evaluator.names
    for values in values_list:
        q = np.array([values[n] for n in names])
        hand = lambda x: evaluator.ref.human.points(dict(zip(names, x)))[-1]
        jac = np.column_stack([(hand(q + e) - hand(q - e)) / 2e-6 for e in np.eye(len(q)) * 1e-6])
        target = evaluator.ref.human_shape(values)
        q_ref, _ = evaluator.reference(target)
        tip = evaluator.ref.dragon_shape(q_ref)[-1]
        for axis in ("z", "y"):
            moved = dict(zip(names, q + np.linalg.pinv(jac) @ (step * axes[axis])))
            q_new, _ = evaluator.solve(evaluator.ref, evaluator.ref.human_shape(moved), q_ref)
            result[axis].append(evaluator.ref.dragon_shape(q_new)[-1] - tip)
    return {k: np.asarray(v) for k, v in result.items()}


def chosen(shift, tolerance):
    """Smallest N whose p95 shift (and that of every larger scanned N) is within tolerance."""
    p95 = np.nanpercentile(shift, 95, axis=0)
    for i, n in enumerate(SAMPLES):
        if np.all(p95[i:] <= tolerance):
            return n
    return None


def plot_shift(shifts, tolerance, length, stem, formats, ylabel="DRAGON centerline shift [% of length]"):
    """Shift vs N: median, p95 and 5-95th band per arm configuration, tolerance shaded.

    shifts: {mode: array (samples, len(SAMPLES))} in % of length.
    """
    from matplotlib.legend_handler import HandlerTuple
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    matplotlib.rcParams.update({
        "font.family": "Times New Roman", "mathtext.fontset": "stix", "font.size": 11,
        "axes.labelsize": 12, "xtick.labelsize": 10, "ytick.labelsize": 10,
        "legend.fontsize": 10, "svg.fonttype": "none",
    })
    fig, ax = plt.subplots(figsize=(6.4, 4.0))
    top = 4 * tolerance
    ax.axhspan(0, tolerance, color="0.88", zorder=0)
    for mode, shift in shifts.items():
        p5, p95 = np.nanpercentile(shift, 5, axis=0), np.nanpercentile(shift, 95, axis=0)
        median = np.nanmedian(shift, axis=0)
        ax.fill_between(SAMPLES, p5, p95, color=COLORS[mode], alpha=0.2, lw=0, zorder=2)
        ax.plot(SAMPLES, median, "o-", ms=2.5, lw=1.2, color=COLORS[mode], zorder=3)
        ax.plot(SAMPLES, p95, "--", lw=1.0, color=COLORS[mode], zorder=3)
    n = max(chosen(shift, tolerance) or SAMPLES[-1] for shift in shifts.values())
    ax.axvline(n, color="k", lw=0.8, ls=":", zorder=1)
    ax.annotate("$N$ = %d" % n, (n, top), xytext=(4, -4), textcoords="offset points", va="top")
    ax.set_ylim(0, top)
    ax.set_xlim(SAMPLES[0] - 1, SAMPLES[-1] + 1)
    ax.set_xticks([2] + list(range(5, SAMPLES[-1] + 1, 5)))
    ax.set_xticks(SAMPLES, minor=True)
    ax.set_xlabel("Number of sample points $N$")
    ax.set_ylabel(ylabel)
    # Right axis: the same shift in millimetres of the DRAGON centerline.
    right = ax.secondary_yaxis("right", functions=(lambda v: v * length / 100, lambda v: v * 100 / length))
    right.set_ylabel("[mm]")
    ax.grid(True, alpha=0.3)
    handles = [Line2D([], [], color=COLORS[m], lw=2.5) for m in shifts] + [Patch(color="0.88")] + [
        Line2D([], [], color="0.3", marker="o", ms=2.5, lw=1.2),
        Line2D([], [], color="0.3", ls="--", lw=1.0),
        tuple(Patch(color=COLORS[m], alpha=0.2, lw=0) for m in shifts)]
    names = [LABELS[m] for m in shifts] + ["Tolerance (%g %%)" % tolerance, "Median",
                                          "95th percentile", "5–95th percentile"]
    ax.legend(handles, names, loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3, frameon=False,
              handler_map={tuple: HandlerTuple(ndivide=None, pad=0)})
    fig.tight_layout()
    paths = []
    for fmt in formats:
        path = "%s.%s" % (stem, fmt)
        fig.savefig(path, dpi=300)
        paths.append(path)
    plt.close(fig)
    return paths


def write_outputs(results, checks, args, length, out_dir, notes):
    paths = []
    table = os.path.join(out_dir, "samples_shift.csv")
    with open(table, "w", newline="") as fp:
        writer = csv.writer(fp)
        writer.writerow(["mode", "set", "N"] + ["%s_%s" % (m, s) for m in METRICS
                                                 for s in ("median", "p5", "p95", "max")])
        for (mode, name), (data, _) in results.items():
            for j, n in enumerate(SAMPLES):
                row = [mode, name, n]
                for m in METRICS:
                    v = data[m][:, j]
                    row += ["%.4f" % x for x in (np.nanmedian(v), np.nanpercentile(v, 5),
                                                np.nanpercentile(v, 95), np.nanmax(v))]
                writer.writerow(row)
    paths.append(table)
    # Per-posture results for later re-analysis.
    raw = os.path.join(out_dir, "samples_raw.npz")
    np.savez_compressed(raw, samples=SAMPLES, **{"%s__%s__%s" % (mode, name, m): data[m]
                                                 for (mode, name), (data, _) in results.items()
                                                 for m in METRICS})
    paths.append(raw)
    summary = os.path.join(out_dir, "summary.txt")
    with open(summary, "w") as fp:
        fp.write("postures per mode and set: %d, reference N: %d, weights: trapezoid\n"
                 % (args.postures, args.reference))
        fp.write("start/previous/rest pose: [0, pi/2]*3, DRAGON centerline length: %.0f mm\n" % length)
        fp.write("".join(line + "\n" for line in notes))
        fp.write("criterion: p95 centerline shift AND p95 free-end displacement <= %g %% of length (%.1f mm)"
                 " for N and all larger scanned N\n" % (args.tolerance, args.tolerance * length / 100))
        for (mode, name), (data, stats) in results.items():
            j20 = SAMPLES.index(20)
            by_shift, by_end = chosen(data["shift"], args.tolerance), chosen(data["end"], args.tolerance)
            fp.write("\n[%s / %s] N >= %s (shift: %s, free end: %s)\n"
                     % (LABELS[mode], name, max(by_shift or SAMPLES[-1], by_end or SAMPLES[-1]), by_shift, by_end))
            fp.write("  N=20: shift p95 %.3f %% (%.1f mm), end p95 %.3f %% (%.1f mm), dq p95 %.2f deg / max %.2f deg\n"
                     % (np.nanpercentile(data["shift"][:, j20], 95), np.nanpercentile(data["shift"][:, j20], 95) * length / 100,
                        np.nanpercentile(data["end"][:, j20], 95), np.nanpercentile(data["end"][:, j20], 95) * length / 100,
                        np.nanpercentile(data["dq"][:, j20], 95), np.nanmax(data["dq"][:, j20])))
            fp.write("  N=20: ratio p5-p95 %.2f-%.2f %%, dJ min %.2e\n"
                     % (np.nanpercentile(data["ratio"][:, j20], 5), np.nanpercentile(data["ratio"][:, j20], 95),
                        np.nanmin(data["dJ"][:, j20])))
            fp.write("  reference: polished %d, postures with dJ<0 at any N %d, ratio undefined %d, solves %s\n"
                     % (stats["polished"], stats["dJ_negative"], stats["ratio_undefined"], stats["status"]))
        for mode in MODES:
            grid, weights = checks[mode]["grid"], checks[mode]["weights"]
            fp.write("\n[%s] reference grid N=%d vs %d: shift median %.4f %% / max %.4f %%\n"
                     % (LABELS[mode], args.reference, 2 * args.reference, np.median(grid), np.max(grid)))
            for key in ("uniform", "trapezoid"):
                v = weights[key]
                fp.write("  N=20 %s weights: free-end error to target median %.2f %% / p95 %.2f %% (%.0f / %.0f mm)\n"
                         % (key, np.median(v), np.percentile(v, 95), np.median(v) * length / 100,
                            np.percentile(v, 95) * length / 100))
        direction = checks["direction"]
        fp.write("\n[Single arm] DRAGON free-end response (comparison frame, normalized) to the hand moved 2 cm:\n")
        for axis, label in (("z", "up"), ("y", "right")):
            mean = direction[axis].mean(0)
            dominant = int(np.argmax(np.abs(mean)))
            fp.write("  hand %s -> mean d = (%.4f, %.4f, %.4f); dominant axis %s%s in %.0f %% of postures\n"
                     % (label, mean[0], mean[1], mean[2], "+" if mean[dominant] > 0 else "-", "xyz"[dominant],
                        100 * np.mean(np.sign(direction[axis][:, dominant]) == np.sign(mean[dominant]))))
    paths.append(summary)
    return paths


def main():
    args = parse_args()
    config, human, dragon = load_models(args.dragon_xacro)
    length = dragon_length_mm(dragon)
    results, checks, notes, streams = {}, {}, [], {}
    for mode in MODES:
        evaluator = Evaluator(config, human, dragon, mode, args.reference)
        motion = A.ArmMotion(human, config, mode)
        sets = [("rom", np.random.default_rng(100))] + [
            ("uniform_seed%d" % s, np.random.default_rng(s)) for s in args.seeds]
        for name, rng in sets:
            values = postures(mode, evaluator.names, name.split("_")[0], rng, args.postures, motion)
            results[(mode, name)] = evaluator.evaluate(values)
            if name == "rom":
                # One posture per second, as /dracomancer/joint_states of this configuration.
                streams[TOPICS[mode] + "/dracomancer/joint_states"] = (np.arange(len(values)), values)
                errors = np.asarray(motion.errors)
                notes.append("[%s] ROM postures: IK direction error median %.2f / p95 %.2f / max %.2f deg,"
                             " > 5 deg in %.0f %% (outside the device workspace)"
                             % (LABELS[mode], np.median(errors), np.percentile(errors, 95), errors.max(),
                                100 * np.mean(errors > 5)))
        check_values = postures(mode, evaluator.names, "rom", np.random.default_rng(200), 100, motion)
        checks[mode] = dict(grid=evaluator.grid_check(check_values[:50], 2 * args.reference),
                            weights=evaluator.weight_check(check_values))
        if mode == "shape":
            checks["direction"] = direction_check(evaluator, check_values)
        else:  # both arms: report the calibration of each arm once
            for side, arm in motion.arms.items():
                notes += ["[%s arm calibration] %s" % (side, line) for line in arm.report()]
    out_dir = args.out_dir or figure_dir("shape_samples")
    os.makedirs(out_dir, exist_ok=True)
    figures = [write_bag(os.path.join(out_dir, "static_postures.bag"), streams)]
    for metric, ylabel in (("shift", "DRAGON centerline shift [% of length]"),
                           ("end", "DRAGON free-end displacement [% of length]")):
        data = {mode: results[(mode, "rom")][0][metric] for mode in MODES}
        figures += plot_shift(data, args.tolerance, length, os.path.join(out_dir, "samples_%s" % metric),
                              args.formats, ylabel=ylabel)
    for path in figures + write_outputs(results, checks, args, length, out_dir, notes):
        print(path)
    print(open(os.path.join(out_dir, "summary.txt")).read())


if __name__ == "__main__":
    main()
