"""Exclusive ownership of actuator output topics, shared with the C++ driver.

The lock identity must match src/control/output_lock.cpp exactly: one
flock()ed file per resolved topic, named dracomancer-<sha256(master\\ntopic)>.lock
in the system temporary directory. Lock files are never unlinked because
another process may already hold that inode.
"""
import fcntl
import hashlib
import os
import tempfile


class OutputLock:
    def __init__(self, topics, master_uri, directory=None):
        directory = directory or tempfile.gettempdir()
        master = master_uri.rstrip('/')
        self._descriptors = []
        try:
            # Sorted unique topics, as std::set iterates in the C++ implementation.
            for topic in sorted(set(topics)):
                digest = hashlib.sha256((master + '\n' + topic).encode()).hexdigest()
                path = os.path.join(directory, 'dracomancer-%s.lock' % digest)
                try:
                    fd = os.open(path, os.O_CREAT | os.O_RDWR | os.O_CLOEXEC, 0o666)
                    self._descriptors.append(fd)
                    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except OSError:
                    raise RuntimeError('Haptic output already owned or unavailable: ' + topic)
        except Exception:
            self.close()
            raise

    def close(self):
        for fd in self._descriptors:
            os.close(fd)
        self._descriptors = []

    def __del__(self):
        self.close()


def claim_output(current_topic, torque_topic, *extra_topics):
    import rospy
    return OutputLock(
        [rospy.resolve_name(topic) for topic in (current_topic, torque_topic, *extra_topics)],
        os.environ.get('ROS_MASTER_URI', 'http://localhost:11311'))
