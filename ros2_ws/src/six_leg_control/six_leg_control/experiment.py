"""Starting the command sources of every stack at once (docs/ARCHITECTURE.md 5.7).

Each source (command_player, policy_runner) runs next to its own stack, on its own machine, and
announces itself once a second on /experiment/ready: which node, which host, which files with
their sha256, and its state. experiment_start lists them and publishes on /experiment/start a
wall-clock start time T a little in the future; every source starts at T by its own clock, so
nothing of the experiment itself crosses the network. The clocks must agree (chrony); the
sources' announcements carry their send time, so experiment_start can see an offset.

The files don't have to be the same on every stack: comparing two models or policies is a use.
experiment_start says when they differ, and every recording has the announcements.
"""
import collections
import hashlib
import json
import os
import socket
import threading
import time

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

READY_TOPIC = '/experiment/ready'
START_TOPIC = '/experiment/start'
QOS = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)            # /experiment/start
# /experiment/ready keeps each source's newest announcement for whoever joins later, so a
# listener has every source as soon as discovery finds it (that takes a few seconds when the
# domain is busy), not only at the next announcement.
READY_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def sleep_until(t, stop):
    """Sleep until wall-clock time t (time.time()); False if stop was set first."""
    while True:
        left = t - time.time()
        if left <= 0:
            return True
        if stop.wait(min(left, 0.05)):
            return False


class Experiment:
    """A source's side of the start protocol. on_start(t, experiment_id) runs in a ROS callback."""

    def __init__(self, node, kind, files, on_start):
        self.node = node
        self.on_start = on_start
        self.info = {
            'node': node.get_fully_qualified_name(),
            'namespace': node.get_namespace(),
            'host': socket.gethostname(),
            'kind': kind,
            'files': [{'name': os.path.basename(f), 'sha256': sha256(f)} for f in files],
            'state': 'loading',
            'experiment': '',
        }
        self.seen = set()
        self.lock = threading.Lock()
        self.pub = node.create_publisher(String, READY_TOPIC, READY_QOS)
        node.create_subscription(String, START_TOPIC, self._on_start, QOS)
        node.create_timer(1.0, self.announce)

    def set(self, **fields):
        with self.lock:
            self.info.update(fields)
        self.announce()

    def announce(self):
        with self.lock:
            self.info['stamp'] = time.time()
            data = json.dumps(self.info)
        try:
            self.pub.publish(String(data=data))
        except Exception:
            if rclpy.ok():
                raise              # else shutting down (Ctrl-C): nothing to announce to

    def _on_start(self, msg):
        try:
            start = json.loads(msg.data)
            t, exp_id = float(start['t']), str(start['id'])
        except (ValueError, KeyError, TypeError):
            self.node.get_logger().warn(f'ignoring a malformed start: {msg.data!r}')
            return
        if exp_id in self.seen:          # experiment_start sends each start a few times
            return
        self.seen.add(exp_id)
        late = time.time() - t
        if late > 0.02:
            self.node.get_logger().error(f'start {exp_id} came {late:.3f} s after its start time: not starting '
                                         '(a slow network or clocks out of sync; check chrony)')
            return
        self.on_start(t, exp_id)


class JointStates:
    """The newest /joint_states of the node's stack, by joint name, and when they come."""

    def __init__(self, node):
        self.msg = None
        self.received = 0.0
        self.index = {}
        self.count = 0                                   # messages so far
        self.stamps = collections.deque(maxlen=50)       # the recent ones' header stamps, s
        self.cond = threading.Condition()
        node.create_subscription(JointState, 'joint_states', self._on_msg, 10)

    def _on_msg(self, msg):
        if not self.index or len(msg.name) != len(self.index):
            self.index = {n: i for i, n in enumerate(msg.name)}
        with self.cond:
            self.msg = msg
            self.received = time.time()
            self.count += 1
            self.stamps.append(msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec)
            self.cond.notify_all()

    def wait_next(self, count, timeout):
        """Wait for a message after the count-th: the newest count, or None after timeout s."""
        with self.cond:
            if self.cond.wait_for(lambda: self.count > count, timeout):
                return self.count
        return None

    def stamp(self):
        """The newest message's header stamp, s."""
        with self.cond:
            return self.stamps[-1] if self.stamps else None

    def period(self):
        """The median time between the recent messages' stamps, s; None with fewer than 10."""
        with self.cond:
            stamps = list(self.stamps)
        return float(np.median(np.diff(stamps))) if len(stamps) >= 10 else None

    def age(self):
        return time.time() - self.received if self.msg else float('inf')

    def get(self, joints):
        """Positions and velocities of joints, in that order (KeyError for a joint not in the message)."""
        msg = self.msg
        i = [self.index[j] for j in joints]
        q = np.asarray(msg.position, float)[i] if msg.position else np.zeros(len(i))
        dq = np.asarray(msg.velocity, float)[i] if msg.velocity else np.zeros(len(i))
        return q, dq


def start_torque(q_cmd, dq_cmd, kp, kd, tau, q, dq):
    """The largest |MIT torque| the first command would ask of a joint at the current state."""
    if len(q) == 0:
        return 0.0
    return float(np.max(np.abs(kp * (q_cmd - q) + kd * (dq_cmd - dq) + tau)))


def quiet_after_shutdown(fn):
    """For a source's worker thread: an error after Ctrl-C shut ROS down is just the shutdown."""
    def run(*args):
        try:
            fn(*args)
        except Exception:
            if rclpy.ok():
                raise
    return run
