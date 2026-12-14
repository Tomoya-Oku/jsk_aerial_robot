#!/usr/bin/env python3
"""Replay one recorded bimanual trajectory in a private DRAGON Gazebo simulation.

Start dragon bringup.launch with sim:=true real_machine:=false headless:=true
on a separate local ROS master. Each run requires a fresh simulated vehicle.
"""

import argparse
import os
from pathlib import Path
import signal
import subprocess
from urllib.parse import urlparse

import numpy as np
import rospy
from gazebo_msgs.srv import GetWorldProperties
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray, UInt8

from hover_report import FALL_HEIGHT, HOVER
from output import figure_dir
from plot_samples import STARTUP
from retarget.shape import DRAGON_JOINTS
from shape_video import read_runs


TOPICS = ['/dragon/' + name for name in (
    'flight_state', 'joint_states', 'joints_ctrl', 'gimbals_ctrl', 'ground_truth',
    'uav/cog/odom', 'uav/baselink/odom', 'debug/fc_f_min', 'debug/fc_t_min',
    'debug/target_vectoring_force', 'debug/pose/pid', 'four_axes/command', 'motor_pwms',
    'teleop_command/start', 'teleop_command/takeoff', 'teleop_command/land',
)] + ['/hover/input', '/hover/sample']


def ensure_simulation():
    uri = urlparse(os.environ['ROS_MASTER_URI'])
    if uri.hostname not in ('127.0.0.1', 'localhost') or uri.port in (None, 11311):
        raise RuntimeError('Use a dedicated local ROS master')
    rospy.init_node('hover_replay')
    if not rospy.get_param('/use_sim_time', False) or rospy.get_param('/dragon/estimation/mode') != 2:
        raise RuntimeError('Expected simulated time and ground-truth state estimation')
    service = '/gazebo/get_world_properties'
    rospy.wait_for_service(service, timeout=8)
    if 'dragon' not in rospy.ServiceProxy(service, GetWorldProperties)().model_names:
        raise RuntimeError('No Gazebo DRAGON')
    rospy.wait_for_message('/dragon/ground_truth', Odometry, timeout=5)


def replay(inputs, q, segment, first, last, out):
    indexes = np.flatnonzero((segment >= first) & (segment <= last))
    if not len(indexes) or segment[indexes[0]] != first or segment[indexes[-1]] != last:
        raise ValueError('invalid segment range')
    # Recover the 40 Hz command trajectory between recorded 10 Hz endpoints.
    # A partial clip needs a separate approach at <= 0.1 rad/s, excluded from its statistics.
    start = indexes[0]
    entry = q[start - 1] if start else STARTUP
    approach = int(np.ceil(np.max(np.abs(entry - STARTUP)) * 40 / .1))
    ensure_simulation()
    latest = {}
    for topic, cls in [('flight_state', UInt8), ('uav/cog/odom', Odometry), ('joint_states', JointState)]:
        rospy.Subscriber('/dragon/' + topic, cls, lambda msg, key=topic: latest.update({key: msg}), queue_size=1)
    teleop = {key: rospy.Publisher('/dragon/teleop_command/' + key, Empty, queue_size=1)
              for key in ['start', 'takeoff', 'land']}
    command = rospy.Publisher('/dragon/joints_ctrl', JointState, queue_size=1)
    sample = rospy.Publisher('/hover/sample', Float64MultiArray, queue_size=10)
    device = rospy.Publisher('/hover/input', JointState, queue_size=10)
    out.mkdir(parents=True, exist_ok=False)
    print(out, flush=True)
    recorder = subprocess.Popen(['rosbag', 'record', '--lz4', '-q', '-O', str(out / 'flight.bag'), *TOPICS],
                                start_new_session=True)

    def wait(state, timeout):
        deadline = rospy.get_time() + timeout
        while not rospy.is_shutdown() and rospy.get_time() < deadline:
            if 'flight_state' in latest and latest['flight_state'].data == state:
                return
            rospy.sleep(.05)
        raise RuntimeError(f'flight state {state} not reached')

    try:
        rospy.sleep(2.)
        wait(0, 5)
        if recorder.poll() is not None or not sample.get_num_connections() or command.get_num_connections() < 2:
            raise RuntimeError('recorder or simulator disconnected')
        state = latest['joint_states']
        initial = np.array([state.position[state.name.index(n)] for n in DRAGON_JOINTS])
        if np.max(abs(initial - STARTUP)) > .08 or not all(p.get_num_connections() for p in teleop.values()):
            raise RuntimeError('wait for Gazebo initialization')
        teleop['start'].publish(Empty())
        wait(2, 15)
        teleop['takeoff'].publish(Empty())
        wait(HOVER, 35)
        rospy.sleep(4.)
        print(f'HOVER at {rospy.get_time():.3f}, approach {approach/40:.2f} s', flush=True)
        clock = rospy.Rate(40)
        previous = entry
        for tick in range(-approach, len(indexes) * 4 + 120):
            if rospy.is_shutdown() or recorder.poll() is not None:
                raise RuntimeError('experiment interrupted')
            stamp = rospy.Time.now()
            odom = latest['uav/cog/odom']
            z = odom.pose.pose.position.z
            # PID violations are recorded for analysis, never used as a shape gate.
            if latest['flight_state'].data != HOVER or z < FALL_HEIGHT:
                print(f'flight interrupted at {stamp.to_sec():.3f} s, z={z:.3f}', flush=True)
                rospy.sleep(3.)
                break
            if tick < 0:
                goal = STARTUP + (entry - STARTUP) * ((tick + approach + 1) / approach)
                seg, index = 0, -1
            else:
                index = indexes[min(tick // 4, len(indexes) - 1)]
                seg = int(segment[index])
                if tick < len(indexes) * 4:
                    previous = q[index - 1] if index else STARTUP
                    goal = previous + (q[index] - previous) * ((tick % 4 + 1) / 4)
                else:
                    goal = q[index]
                row = inputs[index]
                msg = JointState(name=list(row), position=list(row.values()))
                msg.header.stamp = stamp
                device.publish(msg)
            msg = JointState(name=DRAGON_JOINTS, position=goal.tolist())
            msg.header.stamp = stamp
            command.publish(msg)
            # Keep the exact correspondence to the source bag, including the approach.
            sample.publish(Float64MultiArray(data=[stamp.to_sec(), tick, seg, index, *goal]))
            if tick % 200 == 0:
                print(f'{stamp.to_sec():.3f} s   segment {seg}   source {index}   z {z:.3f}', flush=True)
            clock.sleep()
        else:
            print('completed', flush=True)
    finally:
        if recorder.poll() is None:
            os.killpg(recorder.pid, signal.SIGINT)
            recorder.wait(timeout=30)
        if not rospy.is_shutdown() and 'flight_state' in latest and latest['flight_state'].data == HOVER:
            teleop['land'].publish(Empty())
            rospy.sleep(.2)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--samples', type=int, default=20, help='recorded centerline sample count N')
    parser.add_argument('--run', type=int, default=1, help='one-based motion index in the bag')
    parser.add_argument('--segments', type=int, nargs=2, default=(1, 26))
    parser.add_argument('-o', '--output', type=Path, default=Path(figure_dir('hover')))
    args = parser.parse_args()
    runs = read_runs(str(args.directory / 'replay_motion.bag'), f'/both_arms/n{args.samples}')
    if not 1 <= args.run <= len(runs) or not runs[args.run - 1][0]:
        parser.error(f'no bimanual replay for N = {args.samples}, run {args.run}')
    inputs, commands, segments = runs[args.run - 1]
    replay(inputs, commands, segments + 1, *args.segments, args.output)
