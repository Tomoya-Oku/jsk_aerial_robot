#!/usr/bin/env python3
"""Display the centerline of the pose shown by robot_state_publisher."""
import math
import xml.etree.ElementTree as ET

import rospy
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

from retarget.shape import BimanualHumanChain, DRAGON_JOINTS, DragonChain, UrdfModel


class Centerline:
    def __init__(self):
        self.config = rospy.get_param('~shape')
        self.dragon_prefix = rospy.get_param('~dragon_tf_prefix', '')
        self.points = None
        self.publisher = rospy.Publisher('centerline', MarkerArray, queue_size=1, latch=True)
        self.subscriber = rospy.Subscriber('joint_states', JointState, self.update, queue_size=1)

    def setup_model(self):
        # A display can start before the robot that supplies its model and joint states.
        description = rospy.get_param_cached('robot_description', None)
        if not description:
            return False
        model = UrdfModel(description)
        if self.dragon_prefix:
            chain = DragonChain(model, self.config['dragon_tail'])
            self.required = set(DRAGON_JOINTS)
            self.frame = f'{self.dragon_prefix}/link4'
            self.color = (1.0, 0.5, 0.1)
            # The DRAGON chain starts at the tail, offset from the link4 origin.
            self.points = lambda positions: chain.points([positions[name] for name in DRAGON_JOINTS]) + chain.tail
        else:
            chain = BimanualHumanChain(model, self.config)
            self.required = chain.required
            self.frame = chain.base
            self.color = (0.1, 0.8, 1.0)
            self.points = chain.points
        return True

    def update(self, msg):
        if self.points is None:
            try:
                if not self.setup_model():
                    return
            except (KeyError, ValueError, TypeError, ET.ParseError) as error:
                rospy.logwarn_throttle(5., 'Cannot display centerline: %s', error)
                return
        positions = dict(zip(msg.name, msg.position))
        if (len(positions) != len(msg.name) or len(msg.name) != len(msg.position)
                or not self.required.issubset(positions)
                or not all(math.isfinite(positions[name]) for name in self.required)):
            return
        points = [Point(*point) for point in self.points(positions)]
        markers = []
        for kind, width in ((Marker.LINE_STRIP, 0.012), (Marker.SPHERE_LIST, 0.022)):
            marker = Marker()
            marker.header.frame_id = self.frame
            # Keep the latest line attached to the model, including when the pose is held.
            marker.frame_locked = True
            marker.ns, marker.id, marker.type = 'centerline', kind, kind
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = width
            marker.color.r, marker.color.g, marker.color.b = self.color
            marker.color.a = 1.0
            marker.points = points
            markers.append(marker)
        self.publisher.publish(MarkerArray(markers=markers))


if __name__ == '__main__':
    rospy.init_node('centerline')
    centerline = Centerline()
    rospy.spin()
