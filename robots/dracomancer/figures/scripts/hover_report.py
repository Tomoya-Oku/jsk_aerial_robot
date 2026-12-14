#!/usr/bin/env python3
"""Join hover_replay.py telemetry, extract loss-of-hover events and plot the flight."""

import argparse
from collections import defaultdict
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag
from scipy.spatial.transform import Rotation, Slerp

from crash_factors import GIMBALS
import plot_samples as samples
from retarget.shape import DRAGON_JOINTS
from shape_video import link_poses


JOINTS = list(DRAGON_JOINTS) + GIMBALS
BASE = ['x_m', 'y_m', 'z_m', 'qx', 'qy', 'qz', 'qw']
ROTOR = [f'rotor{i}_up' for i in range(1, 5)]
F, T = 'fc_f_min_N', 'fc_t_min_Nm'
# FullVectoring stable_check/pose_thresh in dragon_control.test (upstream
# 9b8bc022). flight_check.py checks each PID callback while in HOVER.
LIMITS = {'pid_xy_m': .10, 'pid_abs_z_m': .10, 'pid_abs_yaw_rad': .10}
HOVER = 5
FALL_HEIGHT = .30  # Additional replay cutoff, also used by hover_replay.py.


def rows(path, fields, data):
    with path.open('x') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(fields)
        writer.writerows(data)


def pose(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    return [p.x, p.y, p.z, q.x, q.y, q.z, q.w]


def hover_errors(msg):
    """Use the controller's tracking errors, including its wrapped yaw error."""
    x, y = msg.x.err_p, msg.y.err_p
    return [math.sqrt(x*x + y*y), abs(msg.z.err_p), abs(msg.yaw.err_p)]


def flight_checks(d, data):
    """Preserve even a single excursion between two 40 Hz command stamps."""
    t = d['ros_s']
    pid = data.get('pid', np.empty((0, 4)))
    ticks = np.searchsorted(t, pid[:, 0], side='right') - 1
    active = ticks >= 0
    for column, key in enumerate(LIMITS, 1):
        d[key] = np.full(len(t), np.nan)
        np.fmax.at(d[key], ticks[active], pid[active, column])

    # Latch the master's verdict over the whole HOVER, including the initial
    # wait. Keep pre-command failures separate from the first mapped pose.
    exceeded = (pid[:, 1:] > list(LIMITS.values())).any(axis=1)
    checked = np.isfinite(pid[:, 1:]).all(axis=1)
    d['pid_divergent'] = np.full(len(t), np.nan)
    if checked.any():
        d['pid_divergent'][max(0, ticks[checked][0]):] = 0.
    if exceeded.any():
        first = np.flatnonzero(exceeded)[0]
        d['pid_divergent'][max(0, ticks[first]):] = 1.
        print('FullVectoring PID limit exceeded at %.6f s from first command' % (pid[first, 0] - t[0]))
    elif not checked.any():
        print('FullVectoring check unavailable: no valid HOVER PID samples')

    # Evaluate the independent fall condition even after HOVER is lost.
    cog = data['cog']
    ticks = np.searchsorted(t, cog[:, 0], side='right') - 1
    active = ticks >= 0
    d['min_z_m'] = np.full(len(t), np.nan)
    np.fmin.at(d['min_z_m'], ticks[active], cog[active, 3])


def read(path, *, include_native=False):
    topics = {'/dragon/' + name: key for key, name in [
        ('cog', 'uav/cog/odom'), ('base', 'uav/baselink/odom'), ('state', 'flight_state'),
        ('joints', 'joint_states'), ('force', 'debug/fc_f_min'), ('torque', 'debug/fc_t_min'),
        ('pid', 'debug/pose/pid')]}
    topics.update({'/hover/sample': 'sample', '/hover/input': 'input'})
    series = defaultdict(list)
    names = {'state': ['state'], 'force': [F], 'torque': [T], 'joints': JOINTS,
             'cog': BASE + ['vx', 'vy', 'vz', 'wx', 'wy', 'wz'],
             'base': ['base_' + k for k in BASE],
             'sample': ['tick', 'segment', 'source_index'] + ['cmd_' + k for k in DRAGON_JOINTS]}
    if include_native:
        # Keep the simulation poses for an independent thrust-axis check at
        # joint timestamps. Read the bag only once for multi-seed studies.
        topics['/dragon/ground_truth'] = 'truth'
    with rosbag.Bag(str(path)) as bag:
        for topic, msg, stamp in bag.read_messages(topics=list(topics)):
            key = topics[topic]
            time = stamp.to_sec()
            if key == 'truth':
                time, values = msg.header.stamp.to_sec(), pose(msg)[3:]
            elif key == 'pid':
                # Match the last received flight state at each PID callback.
                if not series['state'] or series['state'][-1][1] != HOVER:
                    continue
                values = hover_errors(msg)
            elif key == 'sample':
                time, *values = msg.data
            elif key == 'input':
                time = msg.header.stamp.to_sec()
                names.setdefault(key, ['input_' + k for k in msg.name])
                values = msg.position
            elif key == 'joints':
                values = [msg.position[msg.name.index(k)] for k in JOINTS]
                if include_native:
                    series['stamped_joints'].append([msg.header.stamp.to_sec(), *values])
            elif key == 'cog':
                v, w = msg.twist.twist.linear, msg.twist.twist.angular
                values = pose(msg) + [v.x, v.y, v.z, w.x, w.y, w.z]
            elif key == 'base':
                assert msg.child_frame_id.split('/')[-1] == 'fc'
                values = pose(msg)
            else:
                values = [msg.data]
            series[key].append([time, *values])
    data = {k: np.array(v) for k, v in series.items()}
    sample = data['sample']
    assert np.all(np.diff(sample[:, 1]) == 1)
    t0 = sample[0, 0]
    # Keep the actual tick stamps plus the tail of the recording after an abort.
    t = np.r_[sample[:, 0], np.arange(sample[-1, 0] + .025, data['cog'][-1, 0], .025)]
    d = {'time_s': t - t0, 'ros_s': t}
    flight_checks(d, data)
    for key, fields in names.items():
        # Upstream DRAGON does not publish these optional debug streams.
        # Keep the CSV schema without reporting a missing margin as zero.
        if key in ('force', 'torque') and key not in data:
            d[fields[0]] = np.full(len(t), np.nan)
            d[key + '_age_ms'] = np.full(len(t), np.nan)
            continue
        source = data[key]
        idx = np.searchsorted(source[:, 0], t, side='right') - 1
        age = t - source[idx, 0]
        age[idx < 0] = np.nan
        values = source[idx, 1:]
        # Keep the last issued command, but never propagate stale sensor data.
        values[idx < 0] = np.nan
        if key not in ('sample', 'input'):
            values[age > (.5 if key == 'state' else .10)] = np.nan
        d.update(zip(fields, values.T))
        d[key + '_age_ms'] = age * 1000
    cog = data['cog']
    ref = cog[(cog[:, 0] < t0) & (cog[:, 0] >= t0 - 1), 1:4].mean(axis=0)
    print('Reference xyz [m]', ref, 'ticks', len(sample), 'last segment', int(sample[-1, 2]))
    d['drift_m'] = np.hypot(d['x_m'] - ref[0], d['y_m'] - ref[1])
    d['abs_dz_m'] = abs(d['z_m'] - ref[2])
    d['tilt_deg'] = np.degrees(np.arccos(np.clip(1 - 2 * (d['qx']**2 + d['qy']**2), -1, 1)))
    # Vertical projection of each +Z thrust axis in the world, using measured gimbals.
    _, _, dragon = samples.load_models(str(Path(samples.ROBOTS) / 'dragon/robots/quad/v1_5_202601.urdf.xacro'))
    axes = np.full((len(t), 4), np.nan)
    for i, values in enumerate(zip(*(d[k] for k in JOINTS + ['base_' + k for k in BASE[3:]]))):
        if not np.isfinite(values).all():
            continue
        links = link_poses(dragon.model, dict(zip(JOINTS, values)))
        vertical = Rotation.from_quat(values[-4:]).as_matrix()[2] @ links['fc'][:3, :3].T
        axes[i] = [vertical @ links[f'thrust{j}'][:3, 2] for j in range(1, 5)]
    d.update(zip(ROTOR, axes.T))
    if include_native:
        truth = data['truth']
        joints = data['stamped_joints']
        joints = joints[(joints[:, 0] >= t[0]) & (joints[:, 0] <= t[-1])]
        rotor_data = rotor_projections(d, truth, joints, dragon)
        return d, dict(pid=data['pid'], altitude=cog[:, [0, 3]], states=data['state'], rotors=rotor_data)
    return d


def events(d):
    t = d['time_s']
    snapshots, ranges = [], []
    height = d.get('min_z_m', d['z_m'])
    for name, mask in [(k, d[k] > limit) for k, limit in LIMITS.items() if k in d] + [
            ('hover_exit', np.isfinite(d['state']) & (d['state'] != HOVER)), ('fall', height < FALL_HEIGHT)]:
        bounds = np.flatnonzero(np.diff(np.r_[False, mask, False])).reshape(-1, 2)
        for a, b in bounds:
            if name in LIMITS:
                peak = a + np.argmax(d[name][a:b])
            else:
                peak = a + np.nanargmin(height[a:b]) if np.isfinite(height[a:b]).any() else a
            ranges.append((name, a, b, peak))
            for label, i in [('before', np.searchsorted(t, t[a] - 1)), ('onset', a),
                             ('peak', peak), ('last', b - 1)]:
                snapshots.append([len(ranges), name, label, *(v[i] for v in d.values())])
    return snapshots, ranges


def verify_rotors(out, d):
    """Check short axis reversals against Gazebo truth at native joint timestamps."""
    truth, joints = [], []
    topics = ['/dragon/ground_truth', '/dragon/joint_states']
    with rosbag.Bag(str(out / 'flight.bag')) as bag:
        for topic, msg, _ in bag.read_messages(topics=topics):
            stamp = msg.header.stamp.to_sec()
            if topic == topics[0]:
                truth.append([stamp, *pose(msg)[3:]])
            elif d['ros_s'][0] <= stamp <= d['ros_s'][-1]:
                joints.append([stamp, *(msg.position[msg.name.index(k)] for k in JOINTS)])
    _, _, dragon = samples.load_models(str(Path(samples.ROBOTS) / 'dragon/robots/quad/v1_5_202601.urdf.xacro'))
    values = rotor_projections(d, np.asarray(truth), np.asarray(joints), dragon)
    rows(out / 'rotors.csv', ['time_s', 'ros_s', 'segment', *ROTOR, *JOINTS], values)


def rotor_projections(d, truth, joints, dragon):
    """Express measured thrust axes in world coordinates at each joint update."""
    truth = truth[np.r_[np.diff(truth[:, 0]) > 0, True]]
    rotation = Slerp(truth[:, 0], Rotation.from_quat(truth[:, 1:]))
    joints = joints[(joints[:, 0] >= truth[0, 0]) & (joints[:, 0] <= truth[-1, 0])]
    up = rotation(joints[:, 0]).as_matrix()[:, 2]
    values = []
    for z, (t, *angles) in zip(up, joints):
        links = link_poses(dragon.model, dict(zip(JOINTS, angles)))
        vertical = z @ links['fc'][:3, :3].T
        axes = [vertical @ links[f'thrust{j}'][:3, 2] for j in range(1, 5)]
        i = np.searchsorted(d['ros_s'], t, side='right') - 1
        values.append([t - d['ros_s'][0], t, int(d['segment'][i]), *axes, *angles])
    return np.array(values)


def intervals(out, d, ranges):
    """Link event snapshots to time windows for offline feasibility analysis."""
    t = d['time_s']
    table = []
    for index, (name, a, b, peak) in enumerate(ranges, 1):
        prior = slice(np.searchsorted(t, t[a] - 1), a)
        def minimum(key, interval):
            data = d[key][interval]
            return np.nanmin(data) if np.isfinite(data).any() else np.nan
        table.append([index, name, int(d['segment'][a]), t[a], t[b-1], t[peak],
                      minimum(F, prior), minimum(T, prior), minimum(F, slice(a, b)), minimum(T, slice(a, b)),
                      d[F][peak], d[T][peak], d['tilt_deg'][peak], d['z_m'][peak],
                      *(d[k][peak] for k in LIMITS), d['min_z_m'][peak]])
    rows(out / 'intervals.csv', ['id', 'criterion', 'segment', 'start_s', 'last_s', 'peak_s',
                                'min_force_prev_1s_N', 'min_torque_prev_1s_Nm', 'min_force_N', 'min_torque_Nm',
                                'peak_time_force_N', 'peak_time_torque_Nm', 'tilt_deg', 'z_m',
                                *LIMITS, 'min_z_m'],
         sorted(table, key=lambda r: r[3]))


def plots(out, d, ranges):
    t, seg = d['time_s'], d['segment'].astype(int)
    blue, red, teal, gold = '#18578b', '#c34332', '#007967', '#ad6900'
    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False,
                         'axes.spines.left': False, 'axes.spines.bottom': False,
                         'axes.grid': True, 'grid.color': '#dfe6eb', 'grid.linewidth': .65,
                         'axes.axisbelow': True, 'axes.labelcolor': '#27425a', 'text.color': '#173850',
                         'xtick.color': '#486177', 'ytick.color': '#486177', 'xtick.major.size': 0,
                         'ytick.major.size': 0, 'lines.linewidth': 1.1})

    def save(fig, name, title, note):
        fig.text(.083, .957, title, fontsize=17, weight='bold')
        fig.text(.083, .921, note, fontsize=10.5, color='#526476')
        fig.subplots_adjust(top=.86, bottom=.08, left=.085, right=.97, hspace=.22, wspace=.12)
        for ext in ['png', 'pdf']:
            with (out / (name + '.' + ext)).open('xb') as file:
                fig.savefig(file, format=ext, dpi=165)
        plt.close(fig)

    margins = [(F, 'Force [N]', blue), (T, 'Torque [N·m]', teal)]
    checks = [('pid_xy_m', 'XY error [m]', teal), ('pid_abs_z_m', '|Z error| [m]', blue),
              ('pid_abs_yaw_rad', '|Yaw error| [rad]', red)]
    # Older flight.csv files lack PID errors. Do not infer them from odometry.
    metrics = [('tilt_deg', 'Tilt [°]', red), ('min_z_m' if 'min_z_m' in d else 'z_m', 'CoG height [m]', blue)]
    have_pid = all(k in d and np.isfinite(d[k]).any() for k in LIMITS)
    metrics.extend(checks if have_pid else [('drift_m', 'XY drift [m]', teal)])
    metrics.extend(m for m in margins if np.isfinite(d[m[0]]).any())
    fig, axes = plt.subplots(len(metrics), 1, figsize=(13, max(8, 1.8 * len(metrics))), sharex=True)
    for ax, (key, label, color) in zip(axes, metrics):
        ax.plot(t, d[key], color=color, lw=.85)
        ax.set_ylabel(label)
        ax.set_xlim(0, t[-1])
        if key in LIMITS:
            ax.axhline(LIMITS[key], color=gold, ls='--')
        elif key in ('z_m', 'min_z_m'):
            ax.axhline(FALL_HEIGHT, color=gold, ls='--')
        elif key == F:
            ax.axhline(0., color=gold, ls='--')
        for _, a, b, _ in ranges:
            ax.axvspan(t[a], t[b] if b < len(t) else t[-1] + .025, color=red, alpha=.17, lw=0)
            if b == a + 1:
                ax.axvline(t[a], color=red, alpha=.55, lw=.8)
    axes[-1].set_xlabel('Time from first command [s]')
    status = 'PID errors unavailable'
    if 'pid_divergent' in d and np.isfinite(d['pid_divergent']).any():
        status = 'PID limit exceeded' if np.any(d['pid_divergent'] == 1) else 'No PID limit exceeded'
    save(fig, 'hover', 'DRAGON   /   Hover response',
         f'{status}   •   Red marks indicate a PID limit violation, loss of HOVER or a fall.')

    # Use the same real-time windows as the diagnostic video.
    if t[-1] >= 236 and seg[0] == 1:
        details = [('tilt_deg', 'Tilt [°]', red), ('z_m', 'CoG height [m]', blue),
                   ('rotor4_up', 'Rotor 4 · up', gold)] + [m for m in margins if np.isfinite(d[m[0]]).any()]
        fig, grid = plt.subplots(len(details), 3, figsize=(14, 8), sharex='col', sharey='row')
        for j, (a, b) in enumerate([(128, 138), (139, 149), (226, 236)]):
            mask = (t >= a) & (t < b)
            focus = np.flatnonzero(mask)[np.argmin(d['z_m'][mask]) if j == 1 else np.argmax(d['tilt_deg'][mask])]
            grid[0, j].set_title(f"Segment {seg[focus]}   /   {t[focus]:.3f} s", weight='bold')
            for ax, (key, label, color) in zip(grid[:, j], details):
                if j == 0:
                    ax.set_ylabel(label)
                ax.plot(t[mask], d[key][mask], color=color)
                ax.axvline(t[focus], color='#33485a', ls='--', lw=.9)
                ax.plot(t[focus], d[key][focus], 'o', color=color, ms=4)
                ax.set_xlim(a, b)
                ax.set_xticks(np.arange(a, b + 1, 2))
            grid[-1, j].set_xlabel('Replay time [s]')
        save(fig, 'details', 'Hover disturbances   /   Synchronized measurements',
             'Markers show peak tilt (left and right) or minimum height (center).  Rotor 4 · up is the vertical component of the unit thrust axis.')

    mask = (seg >= 12) & (seg <= 26)
    if not np.any(mask):
        return
    fig, axes = plt.subplots(4, 1, figsize=(13, 8), sharex=True)
    for j, k in enumerate(DRAGON_JOINTS[:2]):
        axes[j].plot(t[mask], np.degrees(d['cmd_' + k][mask]), color=gold, label='Command', lw=3)
        axes[j].plot(t[mask], np.degrees(d[k][mask]), color=blue, label='Measured', lw=1.25)
        axes[j].set_ylabel('Joint 1 ' + k[7:] + ' [°]')
        axes[j].legend(loc='lower right', frameon=True, ncol=2)
    for k, color in zip(DRAGON_JOINTS[2:], [blue, teal, gold, red]):
        axes[2].plot(t[mask], np.degrees(d[k][mask]), color=color, label=k.replace('_', ' '))
    axes[2].set_ylabel('Joints 2–3 [°]')
    axes[2].legend(loc='lower right', ncol=4, fontsize=9)
    for j, (k, color) in enumerate(zip(ROTOR, [blue, teal, gold, red])):
        axes[3].plot(t, d[k], color=color, label=f'Rotor {j+1}')
    axes[3].legend(loc='lower right', ncol=4, fontsize=9)
    axes[3].set_ylim(-.03, 1.05)
    axes[3].set_ylabel('Axis · up')
    axes[3].set_xlabel('Time from first command [s]')
    for ax in axes:
        ax.set_xlim(t[mask][0], t[mask][-1])
        for n in np.unique(seg[mask]):
            a, b = t[seg == n][[0, -1]]
            if n % 2:
                ax.axvspan(a, b, color='#6b96b2', alpha=.09, lw=0)
            if ax is axes[0]:
                ax.text((a+b)/2, 1.07, str(n), transform=ax.get_xaxis_transform(), ha='center', fontsize=9)
    save(fig, 'tracking', 'Joint tracking and rotor orientation   /   Segments 12–26',
         'Numbers indicate source segments.  Axis · up = 1 for a vertical upward thrust axis and 0 for a horizontal axis.')


def report(out, plot_only):
    if plot_only:
        data = np.genfromtxt(out / 'flight.csv', delimiter=',', names=True)
        d = {k: data[k] for k in data.dtype.names}
    else:
        d = read(out / 'flight.bag')
    snapshots, ranges = events(d)
    plots(out, d, ranges)
    if plot_only:
        return
    rows(out / 'flight.csv', d, zip(*d.values()))
    rows(out / 'events.csv', ['id', 'criterion', 'point', *d], snapshots)
    intervals(out, d, ranges)
    verify_rotors(out, d)
    metrics = [*LIMITS, 'tilt_deg', 'abs_dz_m', 'drift_m', 'z_m', 'min_z_m', F, T, *ROTOR]
    rows(out / 'extrema.csv', ['metric', 'point', *d],
         ([k, label, *(v[fn(d[k])] for v in d.values())] for k in metrics
          if np.isfinite(d[k]).any()
          for label, fn in [('min', np.nanargmin), ('max', np.nanargmax)]))
    for name, a, b, peak in sorted(ranges, key=lambda r: r[1]):
        print(name, int(d['segment'][a]), d['time_s'][a], d['time_s'][b - 1], d.get(name, d['min_z_m'])[peak])
    for key in [*metrics, 'state']:
        if not np.isfinite(d[key]).any():
            print(key, 'unavailable')
            continue
        print(key, np.nanmin(d[key]), np.nanmax(d[key]), 'missing', np.isnan(d[key]).sum())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--plot-only', action='store_true', help='read the previously exported flight.csv')
    args = parser.parse_args()
    report(args.directory, args.plot_only)
