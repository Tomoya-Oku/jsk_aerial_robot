#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""Bimanual ROM study and legacy move-and-wait comparisons.

  ./replay_samples.py --static 500
  ./replay_samples.py --selection STATIC_DIR/selection.csv --samples 20
  ./replay_samples.py --hands 500

The first command fits independent postures using FK only. The second builds
flight inputs at the selected N, updating the goal at every input sample
without waiting for convergence. Use --wait-for-settle for the old flight
schedule. The third compares hand tracking with identical ROM inputs, both
static and rate-limited. None of these commands launches Gazebo.

Offline companion of plot_samples.py. The Dracomancer input is smooth random
motion within the per-joint human ROM, using the calibrated device directions
and wrist order in shape.yaml (arm_motion.py).
DRAGON's rate limit (safety.yaml max_joint_velocity 0.1 rad/s) is 10-25x
slower than that motion. In the legacy comparison or with --wait-for-settle, each segment
(--segment s) is replayed at its own speed, then the input is held until the
DRAGON command keeps the same shape (centerline change < --settle-tol % of
length over the last --settle-window s; --timeout caps the wait), and the
next segment starts.

The shape command path of control_shape.py is reproduced without ROS:
40 Hz loop; every 4th cycle (10 Hz) one production solve (shape.yaml:
max_iterations, time_budget) from the previous rate-limited command; every
cycle limit_step() with min(max_joint_velocity, URDF velocity) and max_step;
start at the startup pose [0, pi/2] * 3. The feasibility gate (ROS service) is not simulated.

Each N run is compared with the N_REF run (~ continuous) at the settled end of
every segment (the timelines differ because the waits differ):
  shift : RMS distance between the settled DRAGON centerlines [% of length]
  end   : free-end displacement (both arms: larger of the two ends) [% of length]
  dq    : max_i |q_N - q_ref| [deg]

Outputs: figures/CSV/summary including bimanual sample-count selection,
replay_motion.bag (Dracomancer input and DRAGON
command of the N_REF and the selected-N runs, each on its own timeline) and
one top-down VTK video per arm configuration (shape_video.py: one segment per
2 s, --segments segments around the largest settled free-end gap).

  ./replay_samples.py [--modes dual_shape] [--tolerance 1.0] [--duration 120] [--seeds 0 1 2]
  ./replay_samples.py --plot-only REPLAY_DIR/replay_raw.npz --modes dual_shape --formats png svg pdf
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
    task = parser.add_mutually_exclusive_group()
    task.add_argument("--static", type=int, metavar="COUNT", help="independent bimanual device ROM poses per seed")
    task.add_argument("--hands", type=int, metavar="COUNT",
                      help="compare hand errors on COUNT poses, 30 s holds and continuous motion per seed")
    task.add_argument("--selection", metavar="CSV", help="build only the bimanual flight inputs at the static selection")
    parser.add_argument("--samples", type=int, metavar="N",
                        help="use this accepted N with --selection (default: smallest accepted N)")
    task.add_argument("--plot-only", metavar="NPZ", help="plot an existing replay_raw.npz without rerunning ROS or VTK")
    parser.add_argument("--tolerance", type=float, default=1.0,
                        help="allowed p95 centerline shift and free-end displacement [%% of length]")
    parser.add_argument("--reference", type=int, default=1000, help="reference sample count")
    parser.add_argument("--duration", type=float, default=120.0, help="seconds of input motion per seed")
    parser.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2], help="one random motion per seed")
    parser.add_argument("--modes", nargs="+", choices=P.MODES, default=P.MODES, help="arm configurations to evaluate")
    parser.add_argument("--segment", type=float, default=2.0, help="input motion per segment [s]")
    parser.add_argument("--wait-for-settle", action="store_true",
                        help="hold the input after each --selection segment until the command settles")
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
    args = parser.parse_args()
    if args.samples is not None and not args.selection:
        parser.error("--samples requires --selection")
    if args.wait_for_settle and not args.selection:
        parser.error("--wait-for-settle requires --selection")
    if round(args.segment * INPUT_RATE) < 1:
        parser.error("--segment must span at least one input sample")
    return args


def safety():
    cfg = yaml.safe_load(open(os.path.join(P.ROBOT, "config", "control", "safety.yaml")))
    return float(cfg["max_joint_velocity"]), float(cfg["max_step"])


def replay(mapper, probe, values, velocity, max_step, args, record=True):
    """Return segment endpoints and the 10 Hz timeline, carrying joint state across boundaries."""
    per_segment = int(round(args.segment * INPUT_RATE))
    window = int(round(args.settle_window * INPUT_RATE))
    timeout = int(round(args.timeout * INPUT_RATE))
    current, goal = P.STARTUP.copy(), P.STARTUP.copy()
    timeline = dict(input=[], command=[], goal=[], segment=[], waiting=[])
    targets = [mapper.human_shape(value) for value in values]
    settled, waits, timeouts, rejected = [], [], 0, 0

    def instant(index, segment, waiting):
        nonlocal current, goal, rejected
        result = mapper.solve(targets[index], current)
        # An over-budget or failed solve keeps the previous command (control_shape.py).
        goal = np.asarray(result["q"]) if result["ok"] else current.copy()
        rejected += not result["ok"]
        for _ in range(SOLVE_EVERY):
            current = np.asarray(S.limit_step(current, goal, velocity, 1.0 / RATE, max_step))
        if record:
            # Use the completed 10 Hz interval so the final recorded frame is the evaluated pose.
            for key, value in (("input", index), ("command", current.copy()), ("goal", goal.copy()),
                               ("segment", segment), ("waiting", waiting)):
                timeline[key].append(value)

    for segment, start in enumerate(range(0, len(values), per_segment)):
        last = min(start + per_segment, len(values)) - 1
        for index in range(start, last + 1):
            instant(index, segment, False)
        if args.hands or (args.selection and not args.wait_for_settle):
            # The segment boundary is only a reporting marker. The next solve
            # replaces the old goal from the current rate-limited command.
            settled.append(current.copy())
            waits.append(0.)
            continue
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
    return dict(settled=np.asarray(settled), waits=np.asarray(waits), timeouts=timeouts,
                rejected=rejected, timeline=timeline)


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


def plot_selection(result, args, length, configured, out_dir):
    """Compare settled DRAGON shapes to the dense solution at matched input poses."""
    import matplotlib.pyplot as plt

    ns = np.asarray(P.SAMPLES)
    center, end = [np.percentile(result[key], 95, axis=0) for key in ("shift", "end")]
    # The acceptance test applies to each p95 separately and to the whole suffix.
    passes = (center <= args.tolerance) & (end <= args.tolerance)
    accepted = np.logical_and.accumulate(passes[::-1])[::-1]
    minimum = ns[accepted][0] if accepted.any() else None
    path = os.path.join(out_dir, "selection.csv")
    with open(path, "w", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["N", "centerline_p95_pct", "endpoint_p95_pct", "centerline_p95_mm",
                         "endpoint_p95_mm", "passes_at_N", "passes_from_N"])
        writer.writerows(zip(ns, center, end, center * length / 100, end * length / 100, passes, accepted))
    paths = [path]

    # Show the entire sweep on a log scale and the decision region on a linear scale.
    pivot = minimum if minimum is not None else configured
    lo, hi = max(ns[0], min(pivot, configured) - 4), min(ns[-1], max(pivot, configured) + 3)
    region = (ns >= lo) & (ns <= hi)
    ink, blue, orange = "#192d40", "#007889", "#bf4d20"
    fig, (full, detail) = plt.subplots(1, 2, figsize=(11, 5.4))
    fig.subplots_adjust(left=.082, right=.975, bottom=.205, top=.722, wspace=.22)
    fig.text(.038, .923, "Selecting the centerline sample count $N$", color=ink, fontsize=19, weight="bold")
    subtitle = "Static bimanual ROM   /   %d independent poses" if args.static else "Bimanual replay   /   %d settled poses"
    fig.text(.04, .854, subtitle % len(result["shift"]) + "   /   DRAGON reference $N = %d$" % args.reference,
             color="#43586b", fontsize=12)
    for ax in (full, detail):
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#dae2e9", lw=.6)
        for edge in ("top", "right"):
            ax.spines[edge].set_visible(False)
        ax.tick_params(colors=ink)
        ax.set_xlabel("Number of sample points $N$", color=ink)
        ix = slice(None) if ax is full else region
        ax.plot(ns[ix], center[ix], "o-", color=blue, label="Centerline RMS shift", lw=1.6,
                ms=3.2 if ax is full else 5)
        ax.plot(ns[ix], end[ix], "s-", color=orange, label="Larger endpoint shift", lw=1.6,
                ms=3 if ax is full else 5)
        ax.axhline(args.tolerance, color=ink, ls="--", lw=1.1,
                   label="Limit  %g%%  (%.1f mm)" % (args.tolerance, args.tolerance * length / 100))
    full.set_title("All tested sample counts", loc="left", color=ink, weight="bold", pad=10)
    full.set_ylabel("95th percentile [% of DRAGON length]", color=ink)
    full.set_xlim(ns[0] - 1, ns[-1] + 1)
    full.set_xticks([2, 10, 20, 30, 40, 50])
    full.set_yscale("log")
    full.set_yticks([.02, .05, .1, .2, .5, 1, 2, 5, 10, 20])
    full.yaxis.set_major_formatter(plt.FormatStrFormatter("%g"))
    full.minorticks_off()
    full.legend(loc="upper right", framealpha=1, edgecolor="none", fontsize=10.5)

    detail.set_title("Near the acceptance threshold", loc="left", color=ink, weight="bold", pad=10)
    detail.set_ylabel("95th percentile [% of DRAGON length]", color=ink)
    detail.set_xlim(lo - .3, hi + .3)
    detail.set_xticks(ns[region][::max(1, (hi - lo) // 10)])
    detail.set_ylim(0, 1.18 * max(1.3 * args.tolerance, center[region].max(), end[region].max()))
    for n, label, y in [(minimum, "Minimum", .90), (configured, "Configured", .75)]:
        if n is None or n not in ns:
            continue
        detail.axvline(n, ls=":", lw=1, color="#6b7f90", zorder=0)
        detail.text(n, y, "%s $N = %d$" % (label, n), transform=detail.get_xaxis_transform(), ha="center",
                    va="center", fontsize=11, color=ink, bbox=dict(facecolor="white", edgecolor="none", pad=2))
    fig.text(.04, .039, "Both 95th percentiles must stay within the limit at $N$ and every larger tested count.",
             color=ink, fontsize=11.5)
    for fmt in args.formats:
        path = os.path.join(out_dir, "selection." + fmt)
        fig.savefig(path, dpi=300)
        paths.append(path)
    plt.close(fig)
    return paths


def plot_results(results, args, length, configured, out_dir):
    paths = []
    for metric, ylabel in (("shift", "Settled centerline shift [% of length]"),
                           ("end", "Settled free-end displacement [% of length]")):
        paths += P.plot_shift({mode: result[metric] for mode, result in results.items()}, args.tolerance, length,
                              os.path.join(out_dir, "replay_%s" % metric), args.formats, ylabel=ylabel)
    if "dual_shape" in results:
        paths += plot_selection(results["dual_shape"], args, length, configured, out_dir)
    return paths


def hand_errors(args, solver, probe, batches, kind, length):
    """Evaluate all candidates on the same arc-length grid, without hand weighting."""
    speed, step = safety()
    velocity = np.minimum(speed, solver.dragon.velocity)
    errors = []
    for values in batches:
        if kind == "static":
            results = [solver.solve(solver.human_shape(v), P.STARTUP) for v in values]
            if any(not r["ok"] or r["iterations"] >= solver.iterations for r in results):
                raise RuntimeError("incomplete static solve")
            q = [r["q"] for r in results]
        else:
            # Carry the limited command across poses. Measure only the last
            # frame of each hold, or every frame of a continuously moving input.
            frames = round(30 * INPUT_RATE) if kind == "hold" else 1
            inputs = [v for v in values for _ in range(frames)]
            run = replay(solver, probe, inputs, velocity, step, args)
            if run["rejected"]:
                raise RuntimeError("replay exceeded solver budget")
            q = run["timeline"]["command"][frames - 1::frames]
        actual = solver.dragon.centerlines(q, probe.samples, probe.dragon_alignment, probe.centered)
        target = np.array([probe.human_shape(v) for v in values])
        errors.append(np.linalg.norm(actual - target, axis=2) * length)
    dist = np.concatenate(errors)
    metrics = {"centerline_rms": np.sqrt((dist ** 2) @ (probe.sqrt_w[::3] ** 2))}
    if probe.centered:
        metrics.update(right=dist[:, 0], left=dist[:, -1], hands=dist[:, [0, -1]].ravel())
    else:
        metrics.update(right=dist[:, -1])
    return metrics


def hand_study(args, config, human, dragon, length):
    """Compare actual hand-to-tip distances, independent of the solver's weighted RMSE."""
    if args.hands < 1 or args.duration <= 0:
        raise ValueError("positive pose count and duration required")
    out = args.out_dir or figure_dir("hands")
    os.makedirs(out, exist_ok=False)
    print(out, flush=True)
    n = config["samples"]
    candidates = {"baseline": P.trapezoid(n), "configured": config["weights"]}
    for w in (2, 4, 8):
        candidates[f"end{w}"] = [w] + [1.] * (n - 2) + [w]
    with open(os.path.join(out, "hands.csv"), "x", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["mode", "input", "variant", "first_weight", "last_weight", "metric",
                         "count", "mean_mm", "median_mm", "p95_mm", "max_mm", "improved_pct"])
        for mode in dict.fromkeys(args.modes):
            motion = A.DeviceMotion(human, config, mode)
            poses = [motion.postures(np.random.default_rng(s), args.hands) for s in args.seeds]
            trajectories = [motion.trajectory(np.random.default_rng(s), args.duration, INPUT_RATE)[1]
                            for s in args.seeds]
            grid = dict(config, samples=201, weights=P.trapezoid(201))
            probe = S.make_mapper(human, dragon, grid, P.STARTUP, mode, simulation=True)
            for kind, batches in (("static", poses), ("hold", [p[:10] for p in poses]), ("motion", trajectories)):
                baseline = {}
                for name, weights in candidates.items():
                    cfg = dict(config, weights=weights)
                    if kind == "static":
                        cfg.update(max_iterations=5000, time_budget=30., tolerance=1e-12)
                    solver = S.make_mapper(human, dragon, cfg, P.STARTUP, mode, simulation=True)
                    metrics = hand_errors(args, solver, probe, batches, kind, length)
                    if name == "baseline":
                        baseline = metrics
                    for key, error in metrics.items():
                        writer.writerow([mode, kind, name, weights[0], weights[-1], key, error.size,
                                         error.mean(), *np.percentile(error, [50, 95, 100]),
                                         100 * np.mean(error < baseline[key])])


def static_study(args, config, human, dragon, length):
    """Select N without a clock, a floor, joint speed limits or a flight controller."""
    if args.static < 1 or args.reference <= max(P.SAMPLES):
        raise ValueError("use positive pose counts and a reference denser than the sweep")
    out = args.out_dir or figure_dir("static")
    os.makedirs(out, exist_ok=False)
    print(out, flush=True)
    motion = A.DeviceMotion(human, config, "dual_shape")
    evaluator = P.Evaluator(config, human, dragon, "dual_shape", args.reference, max_iterations=5000)
    batches, notes = [], []
    for seed in args.seeds:
        inputs = motion.postures(np.random.default_rng(seed), args.static)
        result, stats = evaluator.evaluate(inputs, record=True)
        result["input"] = np.array([[v[k] for k in motion.names] for v in inputs])
        batches.append(result)
        notes.append(f"Seed {seed}   Reference checks {stats}   Candidate limits reached {int((result['ok'] == 0).sum())}")
        print(notes[-1], flush=True)
        # An incomplete solve can appear accurate when it stays close to its dense initial guess.
        if set(stats["status"]) != {"converged"} or not result["ok"].all():
            raise RuntimeError(f"Seed {seed} has incomplete solves, cannot select N")
        if stats["dJ_negative"] or not all(np.isfinite(result[k]).all() for k in ("shift", "end", "fit")):
            raise RuntimeError(f"Seed {seed} has an invalid reference or shape error, cannot select N")
    data = {k: np.concatenate([b[k] for b in batches]) for k in batches[0]}
    seeds = np.repeat(args.seeds, args.static)
    np.savez_compressed(os.path.join(out, "static.npz"), samples=P.SAMPLES, seed=seeds,
                        input_names=motion.names, reference=args.reference, length_mm=length,
                        tolerance_pct=args.tolerance, **data)
    with open(os.path.join(out, "postures.csv"), "x", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["seed", "pose", *motion.names, *["ref_" + k for k in S.DRAGON_JOINTS]])
        for i, seed in enumerate(seeds):
            writer.writerow([seed, i % args.static + 1, *data["input"][i], *data["q_ref"][i]])
    with open(os.path.join(out, "metrics.csv"), "x", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["seed", "pose", "N", "shift_pct", "end_pct", "fit_pct", "dq_deg",
                         "solve_ms", "iterations", "converged", *S.DRAGON_JOINTS])
        for i, seed in enumerate(seeds):
            for j, n in enumerate(P.SAMPLES):
                writer.writerow([seed, i % args.static + 1, n, data["shift"][i, j], data["end"][i, j],
                                 data["fit"][i, j], data["dq"][i, j], data["solve_ms"][i, j],
                                 int(data["iterations"][i, j]), bool(data["ok"][i, j]), *data["q"][i, j]])
    plot_selection(data, args, length, config["samples"], out)
    n = selected_count(os.path.join(out, "selection.csv"))
    fields = ["shift", "end", "fit", "dq", "solve_ms", "iterations"]
    units = ["shift_mm", "endpoint_mm", "fit_mm", "joint_deg", "solve_ms", "iterations"]
    with open(os.path.join(out, "summary.csv"), "x", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["N"] + [f"{k}_{s}" for k in units for s in ("median", "p95", "max")])
        for j, count in enumerate(P.SAMPLES):
            row = [count]
            for k in fields:
                scale = length / 100 if k in ("shift", "end", "fit") else 1
                row.extend(np.percentile(data[k][:, j] * scale, [50, 95, 100]))
            writer.writerow(row)
    with open(os.path.join(out, "summary.txt"), "x") as stream:
        print("Static bimanual ROM study   /   Geometric fitting and forward kinematics", file=stream)
        print(f"{len(seeds)} independent poses, {args.static} per seed. URDF joint angles in radians.", file=stream)
        print(f"Operator right, forward, up = FC +X, +Y, +Z. DRAGON length {length:.2f} mm.", file=stream)
        print("Previous and rest fixed at [0, pi/2] x 3. Candidate solves start at the dense reference.", file=stream)
        print(f"Reference N = {args.reference}. Trapezoid weights. No dynamics, contact or rate limits.", file=stream)
        print(f"Solver tolerance 1e-12, iteration limit {evaluator.max_iterations}.", file=stream)
        print("Shift and larger endpoint errors compare DRAGON solutions to the dense reference.", file=stream)
        print("Fit is the RMS distance to the mapped operator centerline. It is excluded from selection.", file=stream)
        print(f"Both pooled p95 shifts <= {args.tolerance}% of length at N and every larger tested N.", file=stream)
        print("Selected N =", n, file=stream)
        for seed, batch in zip(args.seeds, batches):
            minima = [P.chosen(batch[k], args.tolerance) for k in ("shift", "end")]
            print(f"Seed {seed}   Minimum N for centerline {minima[0]}, endpoints {minima[1]}.", file=stream)
        print(*notes, sep="\n", file=stream)
    print("Selected N:", n)


def selected_count(path, requested=None):
    """Preserve the study minimum while allowing an explicitly adopted larger N."""
    with open(path, newline="") as stream:
        rows = list(csv.DictReader(stream))
    if [int(r["N"]) for r in rows] != P.SAMPLES:
        raise ValueError("incomplete static selection grid")
    for row in rows:
        if row["passes_from_N"] == "True" and requested in (None, int(row["N"])):
            return int(row["N"])
    if requested is not None:
        raise ValueError(f"N = {requested} was not accepted in the static study")
    raise ValueError("no sample count meets both accuracy criteria")


def command_streams(mode, n, inputs, runs):
    """Keep each seed separate in the bag. read_runs uses gaps over 5 s."""
    times, inputs_rows, commands, offset = [], [], [], 0.0
    for values, run in zip(inputs, runs):
        t = offset + np.arange(len(run["timeline"]["input"])) / INPUT_RATE
        times.append(t)
        inputs_rows += [values[i] for i in run["timeline"]["input"]]
        commands += [dict(zip(S.DRAGON_JOINTS, q)) for q in run["timeline"]["command"]]
        offset = t[-1] + 10.0
    times = np.concatenate(times)
    prefix = "%s/n%d" % (P.TOPICS[mode], n)
    return {prefix + "/dracomancer/joint_states": (times, inputs_rows),
            prefix + "/dragon/joints_ctrl": (times, commands)}


def main():
    args = parse_args()
    modes = tuple(dict.fromkeys(args.modes))
    config, human, dragon = P.load_models(args.dragon_xacro)
    length = P.dragon_length_mm(dragon)
    if args.hands is not None:
        return hand_study(args, config, human, dragon, length)
    if args.static is not None:
        return static_study(args, config, human, dragon, length)
    if args.plot_only:
        with np.load(args.plot_only) as raw:
            if not np.array_equal(raw["samples"], P.SAMPLES):
                raise ValueError("saved N grid does not match the replay")
            results = {mode: {key: raw[mode + "__" + key] for key in ("shift", "end")}
                       for mode in modes if mode + "__shift" in raw}
        if not results:
            raise ValueError("no requested arm configuration in the replay")
        out_dir = args.out_dir or figure_dir("sampling")
        os.makedirs(out_dir, exist_ok=True)
        for path in plot_results(results, args, length, config["samples"], out_dir):
            print(path)
        return
    production = yaml.safe_load(open(os.path.join(P.ROBOT, "config", "control", "shape.yaml")))["shape"]
    max_velocity, max_step = safety()
    velocity = np.minimum(max_velocity, dragon.velocity)
    results, runs_all, notes = {}, {}, []

    def mapper(mode, n):
        # Production solver settings; only samples and weights change.
        cfg = dict(config, samples=n, weights=P.trapezoid(n),
                   max_iterations=production["max_iterations"], time_budget=production["time_budget"])
        return S.make_mapper(human, dragon, cfg, P.STARTUP, mode, simulation=True)

    if args.selection:
        n = selected_count(args.selection, args.samples)
        motion = A.DeviceMotion(human, config, "dual_shape")
        inputs = [motion.trajectory(np.random.default_rng(s), args.duration, INPUT_RATE)[1] for s in args.seeds]
        fixed = mapper("dual_shape", n)
        # Continuous replay has no repeated frames to mark segment boundaries.
        segment_frames = 0 if args.wait_for_settle else round(args.segment * INPUT_RATE)
        runs = [replay(fixed, fixed, v, velocity, max_step, args) for v in inputs]
        out = args.out_dir or figure_dir("commands")
        os.makedirs(out, exist_ok=False)
        with open(os.path.join(out, "runs.csv"), "x", newline="") as stream:
            writer = csv.writer(stream, lineterminator="\n")
            writer.writerow(["N", "run", "seed", "segments", "timeouts", "rejected", "duration_s", "segment_frames"])
            for i, (seed, run) in enumerate(zip(args.seeds, runs), 1):
                writer.writerow([n, i, seed, len(run["waits"]), run["timeouts"], run["rejected"],
                                 len(run["timeline"]["input"]) / INPUT_RATE, segment_frames])
        print(P.write_bag(os.path.join(out, "replay_motion.bag"), command_streams("dual_shape", n, inputs, runs)))
        return

    for mode in modes:
        motion = A.DeviceMotion(human, config, mode)
        inputs = [motion.trajectory(np.random.default_rng(seed), args.duration, INPUT_RATE)[1] for seed in args.seeds]
        angles = np.vstack([motion.coordinates.values(values) for run in inputs for values in run])
        bounds = np.degrees(np.column_stack((angles.min(0), angles.max(0))))
        notes.append("[%s] observed ROM [deg] in order %s: %s" %
                     (P.LABELS[mode], motion.names, np.round(bounds, 2).tolist()))
        ref = mapper(mode, args.reference)
        probe = mapper(mode, 50)  # common settle check for every run
        reference = [replay(ref, probe, v, velocity, max_step, args) for v in inputs]
        data, runs = {m: [] for m in METRICS}, {args.reference: reference}
        rejected = sum(run["rejected"] for run in reference)
        timeouts = 0
        for n in P.SAMPLES:
            candidate = mapper(mode, n)
            candidate_runs = [replay(candidate, probe, v, velocity, max_step, args, record=n == args.video_n)
                              for v in inputs]
            if n == args.video_n:
                runs[n] = candidate_runs
            per_n = [compare(ref, dragon, run["settled"], base["settled"], mode)
                     for run, base in zip(candidate_runs, reference)]
            rejected += sum(run["rejected"] for run in candidate_runs)
            timeouts += sum(run["timeouts"] for run in candidate_runs)
            for j, m in enumerate(METRICS):
                data[m].append(np.concatenate([p[j] for p in per_n]))
            if n == 2 or n % 10 == 0:
                print("[%s] evaluated through N=%d" % (P.LABELS[mode], n), flush=True)
        results[mode] = {m: np.stack(v, axis=1) for m, v in data.items()}
        waits = np.concatenate([r["waits"] for r in reference])
        notes.append("[%s] N=%d run: %d segments, wait to settle median %.1f / p95 %.1f / max %.1f s, timeouts %d"
                     % (P.LABELS[mode], args.reference, len(waits), np.median(waits), np.percentile(waits, 95),
                        waits.max(), sum(r["timeouts"] for r in reference)))
        notes.append("[%s] N sweep: %d settle timeouts, %d rejected solves (including reference)"
                     % (P.LABELS[mode], timeouts, rejected))
        runs_all[mode] = dict(inputs=inputs, runs=runs, probe=probe)

    picks = {}
    for mode in modes:
        thresholds = [P.chosen(results[mode][metric], args.tolerance) for metric in ("shift", "end")]
        picks[mode] = None if None in thresholds else max(thresholds)
    video_n = args.video_n or (P.SAMPLES[-1] if None in picks.values() else max(picks.values()))

    out_dir = args.out_dir or figure_dir("shape_replay")
    os.makedirs(out_dir, exist_ok=True)
    paths = plot_results(results, args, length, config["samples"], out_dir)

    # Bag: the N_REF and selected-N runs, each on its own timeline (runs separated by 10 s).
    streams = {}
    for mode in modes:
        m = runs_all[mode]
        if video_n not in m["runs"]:
            candidate = mapper(mode, video_n)
            m["runs"][video_n] = [replay(candidate, m["probe"], v, velocity, max_step, args) for v in m["inputs"]]
        for n in (args.reference, video_n):
            streams.update(command_streams(mode, n, m["inputs"], m["runs"][n]))
    paths.append(P.write_bag(os.path.join(out_dir, "replay_motion.bag"), streams))

    # Videos: top-down VTK rendering of the bag (one segment per 2 s).
    for path, run, first, last, worst, gap in shape_video.render(out_dir, video_n, args.reference,
                                                               args.segments, args.dragon_xacro, modes=modes):
        paths.append(path)
        notes.append("[video] %s: random motion %d, segments %d-%d (largest settled free-end gap %.0f mm"
                     " at segment %d, N = %d)" % (os.path.basename(path), run, first, last, gap, worst, video_n))

    table = os.path.join(out_dir, "replay_shift.csv")
    with open(table, "w", newline="") as fp:
        writer = csv.writer(fp)
        writer.writerow(["mode", "N"] + ["%s_%s" % (m, s) for m in METRICS for s in ("median", "p95", "max")])
        for mode in modes:
            for j, n in enumerate(P.SAMPLES):
                row = [mode, n]
                for m in METRICS:
                    v = results[mode][m][:, j]
                    row += ["%.4f" % x for x in (np.median(v), np.percentile(v, 95), np.max(v))]
                writer.writerow(row)
    np.savez_compressed(os.path.join(out_dir, "replay_raw.npz"), samples=P.SAMPLES,
                        **{"%s__%s" % (mode, m): results[mode][m] for mode in modes for m in METRICS})
    summary = os.path.join(out_dir, "summary.txt")
    with open(summary, "w") as fp:
        fp.write("input: calibrated device angles within per-joint ROM, seeds %s, %g s each, %g Hz, segments of %g s\n"
                 % (args.seeds, args.duration, INPUT_RATE, args.segment))
        fp.write("ROM [deg] in %s order: %s; 2 s ramp from URDF zero; no coupled ROM or collision model\n"
                 % (S.HUMAN_COORDINATES, A.DEVICE_ROM_DEG.tolist()))
        fp.write("settled: centerline change < %g %% of length over %g s (timeout %g s)\n"
                 % (args.settle_tol, args.settle_window, args.timeout))
        fp.write("loop %g Hz, velocity limit %s rad/s, max_step %g; feasibility gate: not simulated\n"
                 % (RATE, np.round(velocity, 3).tolist(), max_step))
        fp.write("".join(line + "\n" for line in notes))
        fp.write("criterion: p95 settled shift AND free-end displacement <= %g %% (%.1f mm)"
                 " for N and all larger scanned N\n" % (args.tolerance, args.tolerance * length / 100))
        j20 = P.SAMPLES.index(20)
        for mode in modes:
            r = results[mode]
            selection = "N >= %d" % picks[mode] if picks[mode] is not None else "no scanned N passes"
            fp.write("\n[%s] %s (shift: %s, free end: %s)\n" % (
                P.LABELS[mode], selection, P.chosen(r["shift"], args.tolerance),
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
