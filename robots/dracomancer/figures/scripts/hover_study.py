#!/usr/bin/env python3
"""Summarize a fixed-N flight study from runs.csv and seed<seed>/flight.bag.

Use one fresh Gazebo replay per seed, including all segments. Retain native
PID callbacks for the master test and the 40 Hz join for posture inspection.
The compressed telemetry also allows offline analysis without the bags.
"""

import argparse
import csv
from pathlib import Path

import numpy as np

import hover_report as H


def extract(folder):
    """Archive named command-clock channels and higher-rate observations."""
    d, native = H.read(folder / 'flight.bag', include_native=True)
    with (folder / 'telemetry.npz').open('xb') as f:
        np.savez_compressed(f, **d, **native)


def compensation(log, folder):
    """Keep the time and pair logged before the compensation enable check.

    DRAGON bringup disables the correction in simulation. These messages
    identify overlap candidates, not a correction applied to the controller.
    """
    marker = 'do rotor interference torque compensation: '
    with log.open() as f:
        pairs = [(float(line.split()[0]), line.split(marker)[-1].strip()) for line in f
                 if marker in line and ' /dragon/aerial_robot_base_node ' in line]
    H.rows(folder / 'compensation.csv', ['ros_s', 'pair'], pairs)


def tables(folder, seed, planned, duration):
    path = folder / 'telemetry.npz'
    if not path.exists():
        extract(folder)
    with np.load(path) as raw:
        d = dict(raw)
    pid, alt, states, rotors = [d.pop(k) for k in ('pid', 'altitude', 'states', 'rotors')]
    t = d['ros_s']
    if d['tick'][0] != 0 or not np.all(np.diff(t) > 0):
        raise ValueError('expected a full replay from tick zero with increasing timestamps')
    # Separate the launch and the four-second HOVER baseline from the replay.
    baseline = pid[pid[:, 0] < t[0]]
    pid, alt, states = [x[x[:, 0] >= t[0]] for x in (pid, alt, states)]
    if not all(len(x) and np.isfinite(x).all() for x in (pid, alt, states, rotors, baseline)):
        raise ValueError('missing or invalid flight telemetry')
    segments = d['segment'].astype(int)
    # Associate a compensation message with only its nearest 40 Hz cycle.
    # This log flag is descriptive and is never part of the flight verdict.
    log = folder / 'compensation.csv'
    d['compensation_logged'] = np.full(len(t), np.nan)
    if log.exists():
        with log.open() as f:
            stamps = np.array([float(row['ros_s']) for row in csv.DictReader(f)])
        d['compensation_logged'][:] = 0
        idx = np.clip(np.searchsorted(t, stamps), 1, len(t) - 1)
        idx -= (stamps - t[idx - 1] < t[idx] - stamps)
        d['compensation_logged'][idx[np.abs(stamps - t[idx]) <= .0125]] = 1

    def tick(stamp):
        # The latest issued command, including a held final command after an abort.
        return np.searchsorted(t, stamp, side='right') - 1

    # Evaluate each native message once. A latched PID verdict must not turn
    # every subsequent segment into a new incident.
    channels = [(key, pid[:, 0], pid[:, j], pid[:, j] > limit)
                for j, (key, limit) in enumerate(H.LIMITS.items(), 1)]
    channels.extend([('hover_exit', states[:, 0], states[:, 1], states[:, 1] != H.HOVER),
                     ('fall', alt[:, 0], alt[:, 1], alt[:, 1] < H.FALL_HEIGHT)])
    incident_rows, poses, peaks = [], [], []
    triggered = set()

    def snapshot(key, label, stamp, value):
        i = tick(max(t[0], stamp))
        return dict(seed=seed, criterion=key, point=label, observed_s=stamp - t[0],
                    observed_value=value, **{k: v[i] for k, v in d.items()})

    for key, stamps, values, mask in channels:
        triggered.update(segments[tick(stamps[mask])])
        if key != 'hover_exit':
            i = np.argmin(values) if key == 'fall' else np.argmax(values)
            peaks.append(snapshot('height_m' if key == 'fall' else key, 'minimum' if key == 'fall' else 'maximum',
                                  stamps[i], values[i]))
        for a, b in np.flatnonzero(np.diff(np.r_[False, mask, False])).reshape(-1, 2):
            peak = a + (np.argmin(values[a:b]) if key == 'fall' else np.argmax(values[a:b]))
            event = len(incident_rows) + 1
            incident_rows.append(dict(seed=seed, event=event, criterion=key, segment=segments[tick(stamps[a])],
                                      onset_s=stamps[a] - t[0], peak_s=stamps[peak] - t[0],
                                      last_s=stamps[b-1] - t[0], samples=b-a, extreme=values[peak]))
            for label, i in [('before', max(0, np.searchsorted(stamps, stamps[a] - 1.) - 1)),
                             ('onset', a), ('peak', peak), ('last', b - 1)]:
                poses.append(dict(event=event, **snapshot(key, label, stamps[i], values[i])))

    i = np.nanargmax(d['tilt_deg'])
    peaks.append(snapshot('tilt_deg', 'maximum', t[i], d['tilt_deg'][i]))
    i, j = np.unravel_index(np.argmin(rotors[:, 3:7]), rotors[:, 3:7].shape)
    peaks.append(snapshot(H.ROTOR[j], 'minimum', rotors[i, 1], rotors[i, j + 3]))
    # Keep the commanded shape and observed response separate. The native
    # thrust axes are reconstructed using ground truth and all eight gimbal angles.
    track = np.stack([np.abs(d[k] - d['cmd_' + k]) for k in H.DRAGON_JOINTS], axis=1)
    if not np.isfinite(track).all():
        raise ValueError('joint telemetry missing')
    pid_seg, alt_seg = [segments[tick(x[:, 0])] for x in (pid, alt)]

    def metrics(seg=None):
        selected = segments == seg if seg else np.ones(len(t), bool)
        p = pid[pid_seg == seg] if seg else pid
        z = alt[alt_seg == seg, 1] if seg else alt[:, 1]
        axes = rotors[rotors[:, 2] == seg, 3:7] if seg else rotors[:, 3:7]
        if not len(p):
            raise ValueError(f'missing PID coverage in seed {seed}, segment {seg}')
        values = dict(seed=seed, pid_messages=len(p), **dict(zip(H.LIMITS, np.max(p[:, 1:], axis=0))))
        return dict(**values, min_height_m=z.min(), max_height_m=z.max(),
                    max_tilt_deg=np.nanmax(d['tilt_deg'][selected]), min_axis_up=axes.min(),
                    max_joint_lag_deg=np.degrees(track[selected].max()),
                    compensation_log_ticks=d['compensation_logged'][selected].sum())

    per_segment = []
    for seg in np.unique(segments):
        a, b = np.flatnonzero(segments == seg)[[0, -1]]
        per_segment.append(dict(segment=seg, start_s=t[a] - t[0], last_s=t[b] - t[0],
                                violation=seg in triggered, **metrics(seg)))
    pre_bad = np.any(baseline[:, 1:] > list(H.LIMITS.values()))
    expected = round((duration + 3) * 40)
    complete = d['tick'][-1] + 1 == expected and np.array_equal(np.unique(segments), np.arange(1, planned+1))
    exited = np.any(states[:, 1] != H.HOVER)
    fell = np.any(alt[:, 1] < H.FALL_HEIGHT)
    violation = (pid[:, 1:] > list(H.LIMITS.values())).any(axis=1)
    if not complete and not (exited or fell):
        raise ValueError('incomplete recording without an identified flight interruption')
    summary = dict(**metrics(), segments_started=len(per_segment), complete=complete,
                   baseline_pid_messages=len(baseline), baseline_violation=pre_bad,
                   pid_violations=violation.sum(), affected_segments=len(triggered),
                   hover_exit=exited, fall=fell, passed=complete and not (pre_bad or triggered))
    print(summary, flush=True)
    # Plot the actual gimbals at their native rate, not the angles in the
    # static display model. Use the largest tilt among the four thrust axes.
    rotor_tilt = np.degrees(np.arccos(np.clip(rotors[:, 3:7].min(axis=1), -1., 1.)))
    response = [(t - t[0], d['tilt_deg']), (rotors[:, 0], rotor_tilt),
                (t - t[0], np.degrees(track.max(axis=1)))]
    errors = [(pid[:, 0] - t[0], x) for x in pid[:, 1:].T]
    return summary, per_segment, incident_rows, poses, peaks, dict(stability=errors, response=response)


def overview(out, trials, n, plot):
    """Keep flight verdicts separate from the diagnostic attitude channels."""
    plt = H.plt
    fig, grid = plt.subplots(3, len(trials), figsize=(14, 7.6), sharex=True, sharey='row', squeeze=False)
    fig.subplots_adjust(left=.085, bottom=.135, top=.805, right=.97, hspace=.30, wspace=.08)
    ink, muted, red = '#15334b', '#526a7c', '#ba4931'
    if plot == 'stability':
        title = 'DRAGON hover stability'
        labels = ['Horizontal [m]', 'Altitude [m]', 'Yaw [rad]']
        limits = list(H.LIMITS.values())
        note = 'Absolute tracking errors during HOVER. Dashed lines mark the FullVectoring test limits.'
    else:
        title = 'DRAGON attitude and joint response'
        labels = ['Body tilt [°]', 'Rotor tilt [°]', 'Joint error [°]']
        limits = [0., 0., 0.]
        note = 'Rotor tilt is the largest angle from vertical among four thrust axes. Joint error is the largest absolute error across six joints.'
    fig.text(.045, .934, f'{title}   /   N = {n}', fontsize=20, weight='bold', color=ink)
    fig.text(.046, .885, 'Phase 2     •     Bimanual ROM inputs     •     1 m hover     •     No feasibility gate',
             color=muted, fontsize=12)
    for col, (summary, *_, channels) in enumerate(trials):
        grid[0, col].set_title(f'Seed {summary["seed"]}', color=ink, weight='bold', loc='left')
        for row, (limit, label, color) in enumerate(zip(limits, labels, ['#00796e', '#215c96', '#7156a3'])):
            ax = grid[row, col]
            t, err = channels[plot][row]
            k = np.argmax(err)
            ax.set_axisbelow(True)
            ax.grid(color='#e0e8ec', lw=.65)
            for edge in ax.spines.values():
                edge.set_visible(False)
            ax.tick_params(length=0, colors=muted)
            ax.plot(t, err, color=color, lw=.7)
            if limit:
                ax.axhline(limit, ls='--', color=red, lw=1.05)
            ax.scatter(t[k], err[k], color=red if limit and err[k] > limit else color, s=22, zorder=3)
            ax.text(.03, .89, f'Peak  {err[k]:.3f}', transform=ax.transAxes, color=ink, fontsize=10,
                    bbox=dict(facecolor='white', edgecolor='none', alpha=.92, pad=1.5))
            if col == 0:
                ax.set_ylabel(label, color=ink)
            if row == 2:
                ax.set_xlabel('Time from first command [s]', color=ink)
    for row, limit in enumerate(limits):
        grid[row, 0].set_ylim(0, max(limit, max(np.max(r[-1][plot][row][1]) for r in trials)) * 1.24)
    grid[0, 0].set_xlim(0, max(t[-1] for r in trials for t, _ in r[-1][plot]))
    fig.text(.046, .035, note, fontsize=11, color=muted)
    for fmt in ['png', 'pdf']:
        with (out / (plot + '.' + fmt)).open('xb') as f:
            fig.savefig(f, format=fmt, dpi=200)
    plt.close(fig)


def report(out):
    with (out / 'runs.csv').open() as f:
        runs = list(csv.DictReader(f))
    n, = {int(r['N']) for r in runs}
    trials = [tables(out / ('seed' + r['seed']), int(r['seed']), int(r['segments']), float(r['duration_s']))
              for r in runs]
    summary = [r[0] for r in trials]
    segments, incidents, poses, peaks = [[item for trial in trials for item in trial[k]] for k in range(1, 5)]
    H.rows(out / 'summary.csv', summary[0], (r.values() for r in summary))
    H.rows(out / 'segments.csv', segments[0], (r.values() for r in segments))
    H.rows(out / 'intervals.csv', ['seed', 'event', 'criterion', 'segment', 'onset_s', 'peak_s',
                                'last_s', 'samples', 'extreme'], (r.values() for r in incidents))
    H.rows(out / 'events.csv', ['event', *peaks[0]], (r.values() for r in poses))
    H.rows(out / 'extrema.csv', peaks[0], (r.values() for r in peaks))
    for plot in ('stability', 'response'):
        overview(out, trials, n, plot)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    report(parser.parse_args().directory)
