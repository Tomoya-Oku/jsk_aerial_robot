"""Python adapter for the native actuator output lock."""
import os
import tempfile

from ._shape_kernel import acquire_output


class OutputLock:
    def __init__(self, topics, master_uri):
        self._owner = acquire_output(topics, master_uri, tempfile.gettempdir())

    def close(self):
        self._owner = None


def claim_output(current_topic, torque_topic, *extra_topics):
    import rospy
    return OutputLock(
        [rospy.resolve_name(topic) for topic in (current_topic, torque_topic, *extra_topics)],
        os.environ.get('ROS_MASTER_URI', 'http://localhost:11311'))
