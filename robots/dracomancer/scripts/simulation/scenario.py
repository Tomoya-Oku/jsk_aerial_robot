#!/usr/bin/env python3
"""Optional demo trajectories, RViz display, Gazebo wall setup, and hula-hoop display."""
import argparse
import math
import os
from pathlib import Path
import random
import subprocess
import sys
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import rospy
from sensor_msgs.msg import JointState


class NaturalMotion:
    """Generate gradual paired arm movements from a reproducible random seed."""

    interval = 7.0

    def __init__(self, seed):
        self.rng = random.Random(seed)
        self.previous = self.target = [0.0] * 14
        self.segment = -1

    def keyframe(self):
        positions = []
        lift = self.rng.uniform(-1, 1)
        for _ in range(2):
            reach = self.rng.uniform(-1, 1)
            bend = self.rng.uniform(-1, 1)
            positions.extend((
                .24 * reach,
                .16 * lift + .11 * bend,
                self.rng.uniform(-.18, .18),
                -.40 - .23 * bend + .06 * reach,
                self.rng.uniform(-.28, .28),
                .13 * bend + self.rng.uniform(-.09, .09),
                self.rng.uniform(-.16, .16),
            ))
        return positions

    def position(self, elapsed):
        segment = int(elapsed / self.interval)
        while self.segment < segment:
            self.previous, self.target = self.target, self.keyframe()
            self.segment += 1
        phase = elapsed / self.interval - segment
        # Zero velocity and acceleration at each keyframe.
        blend = phase ** 3 * (10 + phase * (-15 + 6 * phase))
        return [start + blend * (end - start) for start, end in zip(self.previous, self.target)]


def publish_demo_motion():
    rospy.init_node("shape_input")
    if not rospy.get_param("/use_sim_time", False):
        raise RuntimeError("shape_input requires simulation time")
    pattern = rospy.get_param("~pattern", "sine")
    if pattern not in ("sine", "natural"):
        raise ValueError("shape_input pattern must be sine or natural")
    natural = NaturalMotion(rospy.get_param("~seed", 27))
    publisher = rospy.Publisher("/dracomancer/joint_cmd", JointState, queue_size=1)
    names = ["%s_joint_%d" % (side, i) for side in ("right", "left") for i in range(1, 8)]
    rate = rospy.Rate(40)
    start = None
    while not rospy.is_shutdown():
        now = rospy.Time.now()
        if now == rospy.Time(0):
            rate.sleep()
            continue
        if start is None:
            start = now
        # Allow five seconds for Gazebo quick_init_pose before moving the arms.
        elapsed = max(0., (now-start).to_sec()-5.)
        msg = JointState()
        msg.header.stamp, msg.name = now, names
        if pattern == "natural":
            msg.position = natural.position(elapsed)
        else:
            msg.position = [.25*math.sin(.3*elapsed), 0., 0., .4*math.sin(.2*elapsed), 0., 0., 0.] + [0.]*7
        publisher.publish(msg)
        rate.sleep()


def wall_sdf(position, size, friction):
    if (len(position) != 3 or len(size) != 3 or
            not all(math.isfinite(float(v)) for v in list(position) + list(size)) or
            any(float(v) <= 0 for v in size) or not math.isfinite(friction) or friction < 0):
        raise ValueError("invalid wall geometry/friction")
    root = ET.Element("sdf", version="1.6")
    model = ET.SubElement(root, "model", name="contact_wall")
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = " ".join(map(str, position)) + " 0 0 0"
    link = ET.SubElement(model, "link", name="wall")
    for tag in ("collision", "visual"):
        item = ET.SubElement(link, tag, name=tag)
        geom = ET.SubElement(item, "geometry")
        ET.SubElement(ET.SubElement(geom, "box"), "size").text = " ".join(map(str, size))
        if tag == "collision":
            ode = ET.SubElement(ET.SubElement(ET.SubElement(item, "surface"), "friction"), "ode")
            for key in ("mu", "mu2"):
                ET.SubElement(ode, key).text = str(friction)
    sensor = ET.SubElement(link, "sensor", name="wall_contacts", type="contact")
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(ET.SubElement(sensor, "contact"), "collision").text = "collision"
    plugin = ET.SubElement(sensor, "plugin", name="wall_contact", filename="libwall_contact.so")
    ET.SubElement(plugin, "robot").text = "dragon"
    ET.SubElement(plugin, "link").text = "link1"
    return ET.tostring(root, encoding="unicode")


def spawn_wall():
    from gazebo_msgs.srv import SpawnModel
    from geometry_msgs.msg import Pose

    rospy.init_node("contact_wall")
    settings = rospy.get_param("/dracomancer/contact/wall")
    xml = wall_sdf(settings["position"], settings["size"], float(settings["friction"]))
    rospy.wait_for_service("/gazebo/spawn_sdf_model")
    initial = Pose()
    initial.orientation.w = 1.0
    response = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)(
        "contact_wall", xml, "", initial, "world")
    if not response.success:
        raise RuntimeError(response.status_message)


def world_path(world):
    """Resolve a bare world name like gazebo.launch's worldtype does."""
    if "/" in world or world.endswith(".world"):
        return world
    import rospkg
    return os.path.join(rospkg.RosPack().get_path("aerial_robot_simulation"),
                        "gazebo_model", "world", world + ".world")


def load_hoops(path):
    """Read hoop models (name prefix 'hoop') from a world file, the single source of truth."""
    hoops = []
    for model in ET.parse(path).getroot().iter("model"):
        name = model.get("name", "")
        collision = model.find("./link/collision")
        if not name.startswith("hoop") or collision is None:
            continue
        segment = [float(v) for v in collision.findtext("pose").split()]
        topic = model.findtext(".//plugin/bumperTopicName")
        hoops.append({
            "name": name,
            "pose": [float(v) for v in model.findtext("pose").split()],
            "ring": math.hypot(segment[0], segment[1]),  # tube centerline radius
            "tube": float(collision.findtext(".//cylinder/radius")),
            "topic": "/" + topic.lstrip("/") if topic else None,
        })
    return hoops


def quaternion(roll, pitch, yaw):
    """SDF rpy (R = Rz Ry Rx) to quaternion (x, y, z, w)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def hoop_markers(hoops, frame="world"):
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker, MarkerArray

    markers = MarkerArray()
    for index, hoop in enumerate(hoops):
        x, y, z, roll, pitch, yaw = hoop["pose"]
        q = quaternion(roll, pitch, yaw)
        for kind in (Marker.LINE_STRIP, Marker.TEXT_VIEW_FACING):
            marker = Marker()
            marker.header.frame_id = frame
            marker.ns = "ring" if kind == Marker.LINE_STRIP else "label"
            marker.id, marker.type, marker.action = index, kind, Marker.ADD
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = x, y, z
            if kind == Marker.LINE_STRIP:
                # Ring in the hoop's local xy plane; line width equals the tube diameter.
                marker.pose.orientation.x, marker.pose.orientation.y, \
                    marker.pose.orientation.z, marker.pose.orientation.w = q
                marker.scale.x = 2 * hoop["tube"]
                marker.points = [Point(hoop["ring"] * math.cos(2 * math.pi * k / 72),
                                       hoop["ring"] * math.sin(2 * math.pi * k / 72), 0.0)
                                 for k in range(73)]
                marker.color.b = marker.color.a = 1.0  # Always blue, as in Gazebo.
            else:
                marker.pose.position.z = z + hoop["ring"] + 0.2
                marker.pose.orientation.w = 1.0
                marker.scale.z = 0.2
                marker.text = hoop["name"]
                marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0
            markers.markers.append(marker)
    return markers


def show_hoops():
    """Publish hoop markers for RViz and log contacts reported by the hoops' bumpers."""
    from gazebo_msgs.msg import ContactsState
    from visualization_msgs.msg import MarkerArray

    rospy.init_node("hula_hoop")
    path = world_path(rospy.get_param("~world", "hula_hoop"))
    hoops = load_hoops(path)
    if not hoops:
        rospy.loginfo("no hoop models in %s", path)
        return 0
    publisher = rospy.Publisher("/hula_hoop/markers", MarkerArray, queue_size=1, latch=True)
    publisher.publish(hoop_markers(hoops))

    # Contact episodes: start/end with the touching collision and peak force.
    # The raw ContactsState topics are the record for analysis (rosbag).
    episodes = {}

    def on_contacts(msg, name):
        if msg.states:
            force = max(math.sqrt(s.total_wrench.force.x ** 2 + s.total_wrench.force.y ** 2 +
                                  s.total_wrench.force.z ** 2) for s in msg.states)
            others = sorted({s.collision2_name if s.collision1_name.startswith(name + "::")
                             else s.collision1_name for s in msg.states})
            episode = episodes.get(name)
            if episode is None:
                episodes[name] = {"start": msg.header.stamp, "peak": force, "with": set(others)}
                rospy.logwarn("%s contact start: %s", name, ", ".join(others))
            else:
                episode["peak"] = max(episode["peak"], force)
                episode["with"].update(others)
        elif name in episodes:
            episode = episodes.pop(name)
            rospy.logwarn("%s contact end: %.3f s, peak %.1f N, %s", name,
                          (msg.header.stamp - episode["start"]).to_sec(), episode["peak"],
                          ", ".join(sorted(episode["with"])))

    for hoop in hoops:
        if hoop["topic"]:
            rospy.Subscriber(hoop["topic"], ContactsState, on_contacts, hoop["name"])
    rospy.loginfo("%d hoops from %s", len(hoops), path)
    rospy.spin()
    return 0


def show_demo_rviz():
    import yaml

    source = Path(os.environ['DRACOMANCER_RVIZ_CONFIG'])
    config = yaml.safe_load(source.read_text(encoding='utf-8'))
    manager = config['Visualization Manager']
    displays = {display['Name']: display for display in manager['Displays']}
    # The same displays follow live TF in view.launch and the fixed comparison pose here.
    displays['DRAGON']['TF Prefix'] = os.environ['DRACOMANCER_DEMO_TF_PREFIX']
    displays['Grid']['Offset'] = {'X': 0.0, 'Y': 1.0, 'Z': 0.0}
    displays['Normalized centerlines']['Enabled'] = True
    manager['Global Options']['Frame Rate'] = 15
    manager['Views']['Current'].update({
        'Distance': 4.8, 'Focal Point': {'X': 0.0, 'Y': 1.0, 'Z': 0.7}, 'Yaw': 3.60,
    })

    remaps = [arg for arg in sys.argv[1:] if ':=' in arg]
    with TemporaryDirectory(prefix='dracomancer-rviz-') as directory:
        demo_config = Path(directory) / source.name
        demo_config.write_text(yaml.safe_dump(config, sort_keys=False), encoding='utf-8')
        try:
            return subprocess.call(['rosrun', 'rviz', 'rviz', '-d', str(demo_config), *remaps])
        except KeyboardInterrupt:
            return 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("motion", "wall", "rviz", "hoops"))
    args = parser.parse_args(rospy.myargv()[1:])
    raise SystemExit({"motion": publish_demo_motion, "wall": spawn_wall, "rviz": show_demo_rviz,
                     "hoops": show_hoops}[args.mode]())
