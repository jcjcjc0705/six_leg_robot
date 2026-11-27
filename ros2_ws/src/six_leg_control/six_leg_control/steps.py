"""Running a command source with the physics steps of Isaac's step gate (docs/ARCHITECTURE.md 6.1).

Read with the computer's clock, the state of the simulation is as late as Isaac's frame: the gate
takes a frame's 5 physics steps in one burst and then draws, so a 50 Hz wall-clock policy sees a
state up to a frame old (p95 about 28 ms, measured), and its commands reach the motor models through
the controllers at their own rates. With the steps clock a source instead computes on the physics
steps themselves, as Isaac Lab does:

  1. every physics step whose number k is a multiple of `every` (4 for a 50 Hz policy at 200 Hz),
     it takes the state of step k from <prefix>/step_state (joints by <prefix>/step_names) and the
     IMU of step k from <prefix>/imu (imu_model_node, stamped with the simulation time);
  2. it publishes its MIT command for step k on <prefix>/step_policy:
       [k, every, q*..., dq*..., kp..., kd..., tau_ff...]   over the gate's joints, in step_names
                                                             order; NaN for joints it doesn't drive;
                                                             a wheel's speed goes in dq*
  3. isaac_sim_hardware's motor_model_node, which answers the gate for every step, waits for that
     command before it answers step k (+ its policy_delay_steps), and uses it from then on.

[k, 0] ends it: the motor models go back to the controllers' commands (damping, as the source no
longer feeds the controllers). The source still sends every command to its controllers as well, so
the recordings hold the same command topics as the robot's.
"""
import json
import threading
import time

import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray, String

ROOT = 13          # the body at the end of step_state: position 3, orientation 4, velocities 3 + 3


class StepClock:
    """The step gate's steps, states and IMU, for a source running on the steps clock.

    Also stands in for JointStates (get, age) and gives the IMU of the step being computed."""

    def __init__(self, node, prefix, physics_hz, every, imu_wait):
        self.node = node
        self.hz = float(physics_hz)
        self.every = int(every)
        self.imu_wait = float(imu_wait)
        self.cond = threading.Condition()
        self.names = None
        self.index = {}
        self.latest = None           # (k, q, dq, body) of the newest step (body: ROOT values)
        self.received = 0.0
        self.due = None              # the newest (k, q, dq, body) with k a multiple of every
        self.imus = {}               # k -> (orientation xyzw, angular velocity body)
        self.imu = None              # newest ((orientation, angular velocity), receive time)
        self.pinned = None           # the step being computed
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, prefix + '/step_names', self._on_names, latched)
        node.create_subscription(Float64MultiArray, prefix + '/step_state', self._on_state, 10)
        node.create_subscription(Imu, prefix + '/imu', self._on_imu, 10)
        self.pub = node.create_publisher(Float64MultiArray, prefix + '/step_policy', 10)

    def _on_names(self, msg):
        names = json.loads(msg.data)
        with self.cond:
            self.names = names
            self.index = {n: i for i, n in enumerate(names)}

    def _on_state(self, msg):
        d = np.asarray(msg.data, float)
        with self.cond:
            if self.names is None or len(d) != 2 + 2 * len(self.names) + ROOT:
                return
            n = len(self.names)
            k = int(d[0])
            self.latest = (k, d[2:2 + n], d[2 + n:2 + 2 * n], d[2 + 2 * n:])
            self.received = time.time()
            if k % self.every == 0:
                self.due = self.latest
                self.cond.notify_all()

    def _on_imu(self, m):
        o, w = m.orientation, m.angular_velocity
        quat, omega = np.array([o.x, o.y, o.z, o.w]), np.array([w.x, w.y, w.z])
        if not (np.all(np.isfinite(quat)) and np.all(np.isfinite(omega))):
            return
        k = int(round((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9) * self.hz))
        with self.cond:
            self.imus[k] = (quat, omega)
            for old in [j for j in self.imus if j < k - 40]:
                del self.imus[old]
            self.imu = (quat, omega), time.time()
            self.cond.notify_all()

    # JointStates' interface: the pinned step while computing, else the newest
    def age(self):
        return time.time() - self.received if self.latest else float('inf')

    def get(self, joints):
        _, q, dq, _ = self.pinned or self.latest
        i = [self.index[j] for j in joints]
        return q[i], dq[i]

    def pose(self):
        """The body's position (world, m) and orientation (x, y, z, w) at the pinned step (else the
        newest): the simulation's own, for a policy that needs the base pose."""
        body = (self.pinned or self.latest)[3]
        return body[:3], body[3:7]

    def ready(self):
        return self.names is not None and self.latest is not None

    def next_step(self, after, stop, timeout):
        """Wait for the next due step after step `after`; pin it with its IMU.
        -> (k, steps skipped since `after`, IMU of exactly that step?) or None on stop or timeout."""
        end = time.time() + timeout
        with self.cond:
            while not stop.is_set():
                if self.due is not None and self.due[0] > after:
                    break
                left = end - time.time()
                if left <= 0:
                    return None
                self.cond.wait(min(left, 0.05))
            else:
                return None
            k = self.due[0]
            imu_end = time.time() + self.imu_wait
            while k not in self.imus and time.time() < imu_end and not stop.is_set():
                self.cond.wait(imu_end - time.time())
            exact = k in self.imus
            self.pinned = self.due
            imu = self.imus.get(k)
        skipped = (k - after) // self.every - 1 if after >= 0 else 0
        return k, max(0, skipped), exact, imu

    def unpin(self):
        self.pinned = None

    def publish(self, k, joints, q, dq, kp, kd, tau, wheels=(), v=()):
        """The command for step k: arrays over joints, wheel speeds v over wheels."""
        n = len(self.names)
        out = np.full((5, n), np.nan)
        for row, a in enumerate((q, dq, kp, kd, tau)):
            out[row, [self.index[j] for j in joints]] = a
        if len(wheels):
            i = [self.index[j] for j in wheels]
            out[:, i] = 0.0
            out[1, i] = v
        self.pub.publish(Float64MultiArray(data=[float(k), float(self.every)] + out.ravel().tolist()))

    def arm(self, k):
        """Tell the motor models a source now runs on the steps (no command yet)."""
        n = len(self.names)
        self.pub.publish(Float64MultiArray(data=[float(k), float(self.every)] + [float('nan')] * (5 * n)))

    def release(self, k):
        self.pub.publish(Float64MultiArray(data=[float(k), 0.0]))
