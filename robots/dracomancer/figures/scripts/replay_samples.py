#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""Closed-loop replay of random human-arm motion for each sample count N (move-and-wait).

Offline companion of plot_samples.py. The Dracomancer input is smooth random
motion inside the human-arm range of motion (arm_motion.py) at human speed.
DRAGON's rate limit (safety.yaml max_joint_velocity 0.1 rad/s) is 10-25x
slower than that motion, so the input is played in segments: each segment
(--segment s) is replayed at its own speed, then the input is held until the
DRAGON command keeps the same shape (centerline change < --settle-tol % of
length over the last --settle-window s; --timeout caps the wait), and the
next segment starts.

The shape command path of control_shape.py is reproduced without ROS:
40 Hz loop; every 4th cycle (10 Hz) one production solve (shape.yaml:
max_iterations, time_budget) from the previous rate-limited command; every
cycle limit_step() with min(max_joint_velocity, URDF velocity) and max_step;
start at the startup pose [0, pi/2] * 3. The feasibility gate (ROS service)
and haptics are NOT simulated.

Each N run is compared with the N_REF run (~ continuous) at the settled end of
every segment (the timelines differ because the waits differ):
  shift : RMS distance between the settled DRAGON centerlines [% of length]
  end   : free-end displacement (both arms: larger of the two ends) [% of length]
  dq    : max_i |q_N - q_ref| [deg]

Outputs: figures/CSV/summary, replay_motion.bag (Dracomancer input and DRAGON
command of the N_REF and the selected-N runs, each on its own timeline) and
one top-down VTK video per arm configuration (shape_video.py: one segment per
2 s, --segments segments around the largest settled free-end gap).

  ./replay_samples.py [--tolerance 1.0] [--duration 120] [--seeds 0 1 2]
"""

import argparse
import csv
import os

import numpy as np
import yaml

import arm_motion as A
import plot_samples as P
import shape_video
from output import figure_dir
from retarget import shape as S


RATE, SOLVE_EVERY = 40.0, 4  # control_shape.py defaults
INPUT_RATE = RATE / SOLVE_EVERY  # the solver reads the input at 10 Hz
METRICS = ["shift", "end", "dq"]


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--tolerance", type=float, default=1.0,
                        help="allowed p95 centerline shift and free-end displacement [%% of length]")
    parser.add_argument("--reference", type=int, default=1000, help="reference sample count")
    parser.add_argument("--duration", type=float, default=120.0, help="seconds of input motion per seed")
    parser.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2], help="one random motion per seed")
    parser.add_argument("--segment", type=float, default=2.0, help="input motion per segment [s]")
    parser.add_argument("--settle-window", type=float, default=1.0, help="shape must hold this long [s]")
    parser.add_argument("--settle-tol", type=float, default=0.05,
                        help="allowed centerline change within the window [%% of length]")
    parser.add_argument("--timeout", type=float, default=60.0, help="longest wait per segment [s]")
    parser.add_argument("--segments", type=int, default=15, help="segments per video (2 s each)")
    parser.add_argument("--video-n", type=int, default=None,
                        help="N drawn in the video (default: N selected by this replay)")
    parser.add_argument("--dragon-xacro", default=os.path.join(
        P.ROBOTS, "dragon", "robots", "quad", "v1_5_202601.urdf.xacro"))
    parser.add_argument("-o", "--out-dir", default=None,
                        help="output directory (default: new dated folder in figures/)")
    parser.add_argument("--formats", nargs="+", default=["png", "svg"],
                        choices=["png", "svg", "pdf"], help="figure formats")
    return parser.parse_args()


def safety():
    cfg = yaml.safe_load(open(os.path.join(P.ROBOT, "config", "control", "safety.yaml")))
    return float(cfg["max_joint_velocity"]), float(cfg["max_step"])


def replay(mapper, probe, values, velocity, max_step, args):
    """Move-and-wait replay. Returns settled commands and the 10 Hz timeline."""
    per_segment = int(round(args.segment * INPUT_RATE))
    window = int(round(args.settle_window * INPUT_RATE))
    timeout = int(round(args.timeout * INPUT_RATE))
    current, goal = P.STARTUP.copy(), P.STARTUP.copy()
    timeline = dict(input=[], command=[], goal=[], segment=[], waiting=[])
    settled, waits, timeouts = [], [], 0

    def instant(index, segment, waiting):
        nonlocal current, goal
        result = mapper.solve(mapper.human_shape(values[index]), current)
        # An over-budget or failed solve keeps the previous command (control_shape.py).
        goal = np.asarray(result["q"]) if result["ok"] else current.copy()
        for key, value in (("input", index), ("command", current.copy()), ("goal", goal.copy()),
                           ("segment", segment), ("waiting", waiting)):
            timeline[key].append(value)
        for _ in range(SOLVE_EVERY):
            current = np.asarray(S.limit_step(current, goal, velocity, 1.0 / RATE, max_step))

    for segment, start in enumerate(range(0, len(values), per_segment)):
        last = min(start + per_segment, len(values)) - 1
        for index in range(start, last + 1):
            instant(index, segment, False)
        # Hold the last input until the commanded shape stops changing.
        history = []
        for count in range(timeout):
            instant(last, segment, True)
            history.append(probe.dragon_shape(current))
            if len(history) > window and np.sqrt((((history[-1] - history[-1 - window]) ** 2).sum(1)
                                                  * probe.sqrt_w[::3] ** 2).sum()) * 100 < args.settle_tol:
                break
        else:
            timeouts += 1
        settled.append(current.copy())
        waits.append((count + 1) / INPUT_RATE)
    timeline = {k: np.asarray(v) for k, v in timeline.items()}
    return dict(settled=np.asarray(settled), waits=np.asarray(waits), timeouts=timeouts, timeline=timeline)


def shapes(ref, dragon, q, mode):
    return dragon.centerlines(q, ref.samples, ref.dragon_alignment, mode != "shape")


def compare(ref, dragon, q_n, q_ref, mode):
    """Dense-grid metrics between two batches of DRAGON joint angles."""
    d_n, d_ref = shapes(ref, dragon, q_n, mode), shapes(ref, dragon, q_ref, mode)
    weights = ref.sqrt_w[::3] ** 2
    shift = 100 * np.sqrt((((d_n - d_ref) ** 2).sum(2) * weights).sum(1))
    ends = [-1] if mode == "shape" else [0, -1]
    end = 100 * np.max([np.linalg.norm(d_n[:, i] - d_ref[:, i], axis=1) for i in ends], axis=0)
    return shift, end, np.degrees(np.abs(q_n - q_ref).max(1))


def main():
    args = parse_args()
    config, human, dragon = P.load_models(args.dragon_xacro)
    length = P.dragon_length_mm(dragon)
    production = yaml.safe_load(open(os.path.join(P.ROBOT, "config", "control", "shape.yaml")))["shape"]
    max_velocity, max_step = safety()
    velocity = np.minimum(max_velocity, dragon.velocity)
    results, runs_all, notes = {}, {}, []

    def mapper(mode, n):
        # Production solver settings; only samples and weights change.
        cfg = dict(config, samples=n, weights=P.trapezoid(n),
                   max_iterations=production["max_iterations"], time_budget=production["time_budget"])
        return S.make_mapper(human, dragon, cfg, P.STARTUP, mode, simulation=True)

    for mode in P.MODES:
        motion = A.ArmMotion(human, config, mode)
        inputs = [motion.trajectory(np.random.default_rng(seed), args.duration, INPUT_RATE)[1] for seed in args.seeds]
        errors = np.asarray(motion.errors)
        notes.append("[%s] random motion IK direction error median %.2f / p95 %.2f / max %.2f deg"
                     % (P.LABELS[mode], np.median(errors), np.percentile(errors, 95), errors.max()))
        ref = mapper(mode, args.reference)
        probe = mapper(mode, 50)  # common settle check for every run
        reference = [replay(ref, probe, v, velocity, max_step, args) for v in inputs]
        data, runs = {m: [] for m in METRICS}, {args.reference: reference}
        for n in P.SAMPLES:
            runs[n] = [replay(mapper(mode, n), probe, v, velocity, max_step, args) for v in inputs]
            per_n = [compare(ref, dragon, run["settled"], base["settled"], mode)
                     for run, base in zip(runs[n], reference)]
            for j, m in enumerate(METRICS):
                data[m].append(np.concatenate([p[j] for p in per_n]))
        results[mode] = {m: np.stack(v, axis=1) for m, v in data.items()}
        waits = np.concatenate([r["waits"] for r in reference])
        notes.append("[%s] N=%d run: %d segments, wait to settle median %.1f / p95 %.1f / max %.1f s, timeouts %d"
                     % (P.LABELS[mode], args.reference, len(waits), np.median(waits), np.percentile(waits, 95),
                        waits.max(), sum(r["timeouts"] for r in reference)))
        runs_all[mode] = dict(inputs=inputs, runs=runs, motion=motion, ref=ref)

    picks = {}
    for mode in P.MODES:
        r = results[mode]
        picks[mode] = max(P.chosen(r["shift"], args.tolerance) or P.SAMPLES[-1],
                          P.chosen(r["end"], args.tolerance) or P.SAMPLES[-1])
    video_n = args.video_n or max(picks.values())

    out_dir = args.out_dir or figure_dir("shape_replay")
    os.makedirs(out_dir, exist_ok=True)
    paths = []
    for metric, ylabel in (("shift", "Settled centerline shift [% of length]"),
                           ("end", "Settled free-end displacement [% of length]")):
        paths += P.plot_shift({mode: results[mode][metric] for mode in P.MODES}, args.tolerance, length,
                              os.path.join(out_dir, "replay_%s" % metric), args.formats, ylabel=ylabel)

    # Bag: the N_REF and selected-N runs, each on its own timeline (runs separated by 10 s).
    streams = {}
    for mode in P.MODES:
        m = runs_all[mode]
        for n in (args.reference, video_n):
            times, inputs_rows, commands, offset = [], [], [], 0.0
            for values, run in zip(m["inputs"], m["runs"][n]):
                t = offset + np.arange(len(run["timeline"]["input"])) / INPUT_RATE
                times.append(t)
                inputs_rows += [values[i] for i in run["timeline"]["input"]]
                commands += [dict(zip(S.DRAGON_JOINTS, q)) for q in run["timeline"]["command"]]
                offset = t[-1] + 10.0
            times = np.concatenate(times)
            prefix = "%s/n%d" % (P.TOPICS[mode], n)
            streams[prefix + "/dracomancer/joint_states"] = (times, inputs_rows)
            streams[prefix + "/dragon/joints_ctrl"] = (times, commands)
    paths.append(P.write_bag(os.path.join(out_dir, "replay_motion.bag"), streams))

    # Videos: top-down VTK rendering of the bag (one segment per 2 s).
    for path, run, first, last, worst, gap in shape_video.render(out_dir, video_n, args.reference,
                                                                   args.segments, args.dragon_xacro):
        paths.append(path)
        notes.append("[video] %s: random motion %d, segments %d-%d (largest settled free-end gap %.0f mm"
                     " at segment %d, N = %d)" % (os.path.basename(path), run, first, last, gap, worst, video_n))

    table = os.path.join(out_dir, "replay_shift.csv")
    with open(table, "w", newline="") as fp:
        writer = csv.writer(fp)
        writer.writerow(["mode", "N"] + ["%s_%s" % (m, s) for m in METRICS for s in ("median", "p95", "max")])
        for mode in P.MODES:
            for j, n in enumerate(P.SAMPLES):
                row = [mode, n]
                for m in METRICS:
                    v = results[mode][m][:, j]
                    row += ["%.4f" % x for x in (np.median(v), np.percentile(v, 95), np.max(v))]
                writer.writerow(row)
    np.savez_compressed(os.path.join(out_dir, "replay_raw.npz"), samples=P.SAMPLES,
                        **{"%s__%s" % (mode, m): results[mode][m] for mode in P.MODES for m in METRICS})
    summary = os.path.join(out_dir, "summary.txt")
    with open(summary, "w") as fp:
        fp.write("input: random human-arm ROM motion, seeds %s, %g s each, %g Hz, segments of %g s\n"
                 % (args.seeds, args.duration, INPUT_RATE, args.segment))
        fp.write("settled: centerline change < %g %% of length over %g s (timeout %g s)\n"
                 % (args.settle_tol, args.settle_window, args.timeout))
        fp.write("loop %g Hz, velocity limit %s rad/s, max_step %g; feasibility gate and haptics: not simulated\n"
                 % (RATE, np.round(velocity, 3).tolist(), max_step))
        fp.write("".join(line + "\n" for line in notes))
        fp.write("criterion: p95 settled shift AND free-end displacement <= %g %% (%.1f mm)"
                 " for N and all larger scanned N\n" % (args.tolerance, args.tolerance * length / 100))
        j20 = P.SAMPLES.index(20)
        for mode in P.MODES:
            r = results[mode]
            fp.write("\n[%s] N >= %d (shift: %s, free end: %s)\n" % (
                P.LABELS[mode], picks[mode], P.chosen(r["shift"], args.tolerance),
                P.chosen(r["end"], args.tolerance)))
            fp.write("  N=20: shift p95 %.3f %% (%.1f mm) max %.3f %%, end p95 %.1f mm, dq p95 %.2f deg / max %.2f deg\n"
                     % (np.percentile(r["shift"][:, j20], 95), np.percentile(r["shift"][:, j20], 95) * length / 100,
                        r["shift"][:, j20].max(), np.percentile(r["end"][:, j20], 95) * length / 100,
                        np.percentile(r["dq"][:, j20], 95), r["dq"][:, j20].max()))
    for path in paths + [table, summary]:
        print(path)
    print(open(summary).read())


if __name__ == "__main__":
    main()
