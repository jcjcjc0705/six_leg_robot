"""Run an ONNX policy on one robot stack, from the start time /experiment/start names.

    ros2 run six_leg_control policy_runner --ros-args -p file:=/experiments/walk.onnx                 # real robot
    ros2 run six_leg_control policy_runner --ros-args -r __ns:=/sim -p file:=/experiments/walk.onnx \\
        -p clock:=steps                                                                              # Isaac copy

(ros2 run six_leg_control experiment policy does this for every stack on the machine.) Closed loop:
each copy reads its own stack's state, so the stacks get the same policy, not the same
commands, and they drift apart; that's the point when checking how a policy transfers, and why
model fitting uses open-loop sequences instead (docs/ARCHITECTURE.md 5.7, 6.4). The model and its
observation and action layout are described in policy.py.

Inputs: joint_states (this stack), the IMU (imu_source: imu = sensor_msgs/Imu on imu_topic, the
stack's <namespace>/imu, which in Isaac comes from the step gate of scene_gate.usda; a message with
NaN in it, as the simulated IMU sends while the simulator doesn't run, counts as none; odom =
nav_msgs/Odometry on odom_topic, Isaac's body pose, for the real-time scene.usda, which has no IMU:
its angular velocity is in the world frame, odom_angular_frame, and is turned into the body's), and
the velocity command on cmd_topic (geometry_msgs/Twist, absolute /cmd_vel by default, so one
command reaches the copy on its domain whatever its namespace; zero if older than cmd_timeout).

Clock (clock):
  states  (default; the real robot) a step on every n-th joint_states message, right when it comes,
          n = the policy's period over the messages' (2 for 50 Hz at 100 Hz), with the IMU of the
          same control cycle. The command reaches the controllers before their next cycle, so every
          command acts two control cycles after its state was measured: 20 ms at 100 Hz, measured on
          the bench, which the simulation copies (policy_delay_steps in robot/config/actuators.yaml).
  wall    a step every 1/rate s of the computer's clock on the newest state. Its phase against the
          controllers' cycle is chance: a step that lands just before a cycle misses it, so the
          delay is 20 or 30 ms, and as both clocks are steady, usually the same for a whole run.
  steps   a step every physics_hz/rate physics steps of Isaac's step gate (scene_gate.usda), on
          that step's state and IMU, its command applied by the motor models policy_delay_steps
          later (steps.py; the Isaac copy, which `experiment policy` runs this way). Stand time is then
          simulation time.

A gait policy (one with a track, policy.py) starts its track when the policy starts (after
stand_time): policy step n uses the track's row n, and the base pose for track_error comes from
pose_source, in the track's frame: the base's pose at the start is the track's start. It is
announced on /experiment/ready as track_start (and track_step, the physics step, with the steps
clock), so a recording can be lined up with the track. At the track's end, on_end: hold keeps
sending the track's last row (no policy; state holding), stop stops sending (state done; the
controllers go to damping after their timeout).

Parameters:
  file              the policy (.onnx)
  clock             states, wall or steps (see above); steps: step_prefix (/isaac), physics_hz (200)
  imu_wait          s to wait for the IMU of the step (states: stamped like the joint_states that
                    triggered it; steps: of that physics step) before using the newest
                    (states 0.002, steps 0.01)
  stand_time        s. If > 0, first ramp kp from 0 to the policy's kp over this time with q* at
                    the default pose, then start the policy. 0: start the policy at once.
  max_start_torque  N*m. With stand_time 0, the first action's MIT torque at the current state
                    must stay under this on every joint, or the runner doesn't start. 0 = no check.
  max_input_age     s. joint_states or the IMU older than this while running stops the policy
                    (the controllers then go to damping after their 0.5 s timeout).
  pose_source       for a policy that needs the base pose (track_error): steps (the step gate's
                    body pose: Isaac, clock steps; the default there) or odom (nav_msgs/Odometry
                    on pose_topic, e.g. the state estimate; the default otherwise)
  pose_topic        (odom)
  on_end            a gait policy at its track's end: hold (default) or stop
"""
import math
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu

from .experiment import Experiment, JointStates, quiet_after_shutdown, sleep_until, start_torque
from .policy import Policy, quat_rotate_inverse
from .stack import Stack
from .steps import StepClock

GRAVITY = np.array([0.0, 0.0, -1.0])
STEP_TIMEOUT = 1.0     # s without a due physics step before a steps-clock policy stops
LATE_MARGIN = 0.0005   # s: a command out later than a control period minus this after its state's
                       # stamp may reach the controllers after their next cycle has begun


class Runner(Node):
    def __init__(self):
        super().__init__('policy_runner')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.file = p('file', '')
        imu_source = p('imu_source', 'imu')
        imu_topic = p('imu_topic', 'imu')
        odom_topic = p('odom_topic', '/isaac/odom')
        # Isaac's odometry (test04's graph) gives the angular velocity in the world frame
        # (measured 2026-11-19: root turned 90 deg about x, spinning about world z -> (0, 0, 1)).
        self.odom_angular_frame = p('odom_angular_frame', 'world')
        cmd_topic = p('cmd_topic', '/cmd_vel')
        self.cmd_timeout = float(p('cmd_timeout', 0.5))
        self.stand_time = float(p('stand_time', 0.0))
        self.max_start_torque = float(p('max_start_torque', 5.0))
        self.max_input_age = float(p('max_input_age', 0.1))
        self.clock = p('clock', 'states')
        step_prefix = p('step_prefix', '/isaac')
        physics_hz = float(p('physics_hz', 200.0))
        imu_wait = float(p('imu_wait', -1.0))
        pose_source = p('pose_source', '')
        pose_topic = p('pose_topic', 'odom')
        self.on_end = p('on_end', 'hold')
        if self.clock not in ('states', 'wall', 'steps'):
            raise RuntimeError('clock is states, wall or steps')
        self.imu_wait = imu_wait if imu_wait >= 0 else (0.01 if self.clock == 'steps' else 0.002)
        self.imu_source = imu_source
        if not self.file:
            raise RuntimeError('set the file parameter (-p file:=/experiments/<name>.onnx)')
        if imu_source not in ('imu', 'odom') or self.odom_angular_frame not in ('body', 'world'):
            raise RuntimeError('imu_source is imu or odom; odom_angular_frame is body or world')
        self.pose_source = pose_source or ('steps' if self.clock == 'steps' else 'odom')
        if self.pose_source not in ('steps', 'odom') or (self.pose_source == 'steps' and self.clock != 'steps'):
            raise RuntimeError('pose_source is steps (with clock steps) or odom')
        if self.on_end not in ('hold', 'stop'):
            raise RuntimeError('on_end is hold or stop')

        self.policy = Policy(self.file)
        self.stack = Stack(self)
        log = self.get_logger()
        pol, st = self.policy, self.stack
        extra = sorted(set(pol.joints) - set(st.dm_joints))
        missing = sorted(set(st.dm_joints) - set(pol.joints))
        if extra or missing:
            raise RuntimeError('the policy and this stack drive different joints: '
                               + (f'not on this stack: {", ".join(extra)}; ' if extra else '')
                               + (f'not in the policy: {", ".join(missing)}' if missing else ''))
        no_wheel = sorted(set(pol.wheels) - set(st.wheel_joints))
        if no_wheel:
            raise RuntimeError(f'the policy drives wheels this stack doesn\'t have: {", ".join(no_wheel)}')
        # the policy's outputs in the stack's order; stack wheels the policy doesn't drive get 0
        self.dm_index = np.array([pol.joints.index(j) for j in st.dm_joints], int)
        self.wheel_index = [pol.wheels.index(j) if j in pol.wheels else -1 for j in st.wheel_joints]
        self.kp = pol.kp[self.dm_index]
        self.kd = pol.kd[self.dm_index]
        self.zeros = np.zeros(len(st.dm_joints))
        self.track = pol.track
        self.n = 0                 # policy steps since the policy started (a gait policy's place on its track)
        self.origin = None         # the base's world pose (x, y, yaw) at the start: the track's start
        self.k_now = None          # the physics step being computed (clock steps)
        self.odom_pose = None      # newest ((position, orientation xyzw), receive time) on pose_topic
        log.info(f'{self.file}: {pol.n_obs} observations, {pol.n_action} actions at {pol.rate:g} Hz; '
                 f'controllers {st.describe()}')
        if self.track is not None:
            log.info(f'track {self.track.spec.get("gait")}: {self.track.length} rows '
                     f'({self.track.length / pol.rate:.1f} s); at its end: {self.on_end}'
                     + (f'; base pose from {self.pose_source}' if pol.needs_pose else ''))

        self.imu = None            # (orientation xyzw, angular velocity body), receive time
        self.imu_stamp = None      # the IMU message's header stamp, s (imu_source imu)
        self.steps = None
        self.every = self.period = None   # clock states: a step every `every` joint_states, `period` s apart
        if self.clock == 'steps':
            every = physics_hz / pol.rate
            if abs(every - round(every)) > 1e-6:
                raise RuntimeError(f'clock steps: the policy\'s {pol.rate:g} Hz isn\'t a whole number of '
                                   f'{physics_hz:g} Hz physics steps')
            self.steps = StepClock(self, step_prefix, physics_hz, round(every), self.imu_wait)
            self.states = self.steps
            log.info(f'clock steps: a policy step every {round(every)} physics steps of {step_prefix}/step_state')
        else:
            self.states = JointStates(self)
            if imu_source == 'imu':
                self.create_subscription(Imu, imu_topic, self.on_imu, 10)
            else:
                self.create_subscription(Odometry, odom_topic, self.on_odom, 10)
        self.cmd = (np.zeros(3), 0.0)
        self.create_subscription(Twist, cmd_topic, self.on_cmd, 10)
        if pol.needs_pose and self.pose_source == 'odom':
            self.create_subscription(Odometry, pose_topic, self.on_pose, 10)

        self.stop = threading.Event()
        self.pending = None
        self.t0 = None
        self.exp = Experiment(self, 'policy', pol.files, self.on_start)
        self.exp.set(state='ready', joints=len(st.dm_joints) + len(st.wheel_joints),
                     stand_time=self.stand_time, max_start_torque=self.max_start_torque, clock=self.clock)
        self.thread = threading.Thread(target=quiet_after_shutdown(self.worker), daemon=True)
        self.thread.start()
        log.info('ready: waiting for /experiment/start (ros2 run six_leg_control experiment start)')

    def on_imu(self, m):
        o, w = m.orientation, m.angular_velocity
        quat, omega = np.array([o.x, o.y, o.z, o.w]), np.array([w.x, w.y, w.z])
        if np.all(np.isfinite(quat)) and np.all(np.isfinite(omega)) and np.linalg.norm(quat) > 0.5:
            self.imu = (quat, omega), time.time()
            self.imu_stamp = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec

    def on_odom(self, m):
        o, w = m.pose.pose.orientation, m.twist.twist.angular
        quat, omega = np.array([o.x, o.y, o.z, o.w]), np.array([w.x, w.y, w.z])
        if self.odom_angular_frame == 'world':
            omega = quat_rotate_inverse(quat, omega)
        self.imu = (quat, omega), time.time()

    def on_pose(self, m):
        p, o = m.pose.pose.position, m.pose.pose.orientation
        self.odom_pose = (np.array([p.x, p.y, p.z]), np.array([o.x, o.y, o.z, o.w])), time.time()

    def base_pose(self):
        """The base's world pose (position, orientation xyzw) from pose_source, or None."""
        if self.pose_source == 'steps':
            return self.steps.pose()
        if self.odom_pose is None or time.time() - self.odom_pose[1] > self.max_input_age:
            return None
        return self.odom_pose[0]

    def track_pose(self):
        """The base's (x, y, yaw) in the track's frame: its pose at the start is the track's start."""
        got = self.base_pose()
        if got is None:
            raise RuntimeError('no base pose')
        (p, (x, y, z, w)) = got
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        if self.origin is None:
            self.origin = (p[0], p[1], yaw)
        x0, y0, yaw0 = self.origin
        c, s = math.cos(yaw0), math.sin(yaw0)
        dx, dy = p[0] - x0, p[1] - y0
        b = self.track.body[0]
        return (b[0] + c * dx + s * dy, b[1] - s * dx + c * dy, math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))

    def reset_policy(self):
        self.policy.reset()
        self.n = 0
        self.origin = None

    def on_cmd(self, m):
        self.cmd = np.array([m.linear.x, m.linear.y, m.angular.z]), time.time()

    def on_start(self, t, exp_id):
        if self.t0 is not None:
            self.get_logger().warn(f'start {exp_id}: still running, ignored')
            return
        self.get_logger().info(f'start {exp_id} in {t - time.time():.3f} s')
        self.pending = (t, exp_id)

    def inputs_age(self):
        imu = self.steps.imu if self.steps else self.imu
        imu_age = time.time() - imu[1] if imu else float('inf')
        return max(self.states.age(), imu_age)

    def send(self, k, q, dq, kp, kd, tau, v):
        """A command over dm_joints and wheel speeds: to the motor models for step k (steps clock),
        then to the controllers."""
        st = self.stack
        if self.steps:
            self.steps.publish(k, st.dm_joints, q, dq, kp, kd, tau, st.wheel_joints, v)
        st.publish(q, dq, kp, kd, tau, v)

    def step(self):
        """One policy step: -> (q* in the stack's order, wheel speeds); None once a gait policy's
        track has ended with on_end stop."""
        (quat, omega), _ = self.imu
        cmd, t_cmd = self.cmd
        if time.time() - t_cmd > self.cmd_timeout:
            cmd = np.zeros(3)
        pol, t, n = self.policy, self.track, self.n
        if t is not None and n >= t.length - 1:          # the track's end: its last row, no policy
            if n == t.length - 1:
                self.n += 1
                self.get_logger().info(f'the track has ended: {"holding its last row" if self.on_end == "hold" else "stopping"}')
                self.exp.set(state='holding' if self.on_end == 'hold' else 'done', track_end=time.time())
            if self.on_end == 'stop':
                return None
            v = np.array([t.wheel[-1][i] if i >= 0 else 0.0 for i in self.wheel_index])
            return t.q[-1][self.dm_index], v
        pose = self.track_pose() if pol.needs_pose else None
        if t is not None and n == 0:
            self.exp.set(track_start=time.time(), **({'track_step': self.k_now} if self.k_now is not None else {}))
        obs = pol.observe(omega, quat_rotate_inverse(quat, GRAVITY), cmd, self.states.get, step=n, pose=pose)
        q_cmd, wheel, _ = pol.act(obs, step=n)
        self.n += 1
        v = np.array([wheel[i] if i >= 0 else 0.0 for i in self.wheel_index])
        return q_cmd[self.dm_index], v

    def refuse(self, exp_id, why):
        self.get_logger().error(f'start {exp_id}: not starting: {why}')
        self.exp.set(state='refused', experiment=exp_id, reason=why)

    def worker(self):
        while not self.stop.is_set():
            pending = self.pending
            if not pending:
                self.stop.wait(0.01)
                continue
            if not sleep_until(pending[0], self.stop):
                return
            self.pending = None
            self.run(*pending)

    def run(self, t0, exp_id):
        log, st, pol = self.get_logger(), self.stack, self.policy
        sc = self.steps
        if sc:
            if not sc.ready():
                return self.refuse(exp_id, 'clock steps: no step gate (scene_gate.usda playing?)')
            unknown = [j for j in st.dm_joints + st.wheel_joints if j not in sc.index]
            if unknown:
                return self.refuse(exp_id, f'not in the step gate\'s joints: {", ".join(unknown)}')
            if self.count_publishers(sc.pub.topic_name) > 1:
                return self.refuse(exp_id, f'another source runs on the steps ({sc.pub.topic_name})')
            self.imu = sc.imu
        if self.inputs_age() > self.max_input_age:
            return self.refuse(exp_id, f'no joint_states or IMU in the last {self.max_input_age} s')
        if self.clock == 'states':
            period = self.states.period()
            every = round(1.0 / (pol.rate * period)) if period else 0
            if every < 1 or abs(every * period * pol.rate - 1.0) > 0.05:
                return self.refuse(exp_id, f'clock states: the policy\'s {pol.rate:g} Hz isn\'t a whole number of '
                                           f'joint_states periods ({1e3 * (period or 0):.2f} ms); clock:=wall runs '
                                           'it on the computer\'s clock')
            self.every, self.period = every, period
            log.info(f'clock states: a policy step on every {every}th joint_states ({1e3 * period:.2f} ms apart)')
        others = st.other_publishers()
        if others:
            return self.refuse(exp_id, f'something else also sends to {", ".join(others)} '
                                       '(mirror_commands? MIRROR=false turns it off)')
        if pol.needs_pose and self.base_pose() is None:
            return self.refuse(exp_id, 'the policy needs the base pose and there is none (pose_source '
                                       f'{self.pose_source}: no recent nav_msgs/Odometry on pose_topic)')
        self.reset_policy()
        self.k_now = None
        self.exp.set(track_start=None, track_step=None, track_end=None)
        if self.stand_time <= 0 and self.max_start_torque > 0:
            q_cmd, _ = self.step()
            self.reset_policy()
            q, dq = self.states.get(st.dm_joints)
            torque = start_torque(q_cmd, self.zeros, self.kp, self.kd, self.zeros, q, dq)
            if torque > self.max_start_torque:
                return self.refuse(exp_id, f'the first action would ask {torque:.1f} N*m of a joint '
                                           f'(max_start_torque {self.max_start_torque}); use stand_time')
        self.t0 = t0
        self.exp.set(state='standing' if self.stand_time > 0 else 'running', experiment=exp_id,
                     started=t0, reason='')
        log.info(f'started {exp_id} ({1000 * (time.time() - t0):.1f} ms after the start time)')
        default = pol.default[self.dm_index]
        no_wheels = np.zeros(len(st.wheel_joints))
        try:
            if sc:
                self.loop_steps(default, no_wheels)
            elif self.clock == 'states':
                self.loop_states(t0, default, no_wheels)
            else:
                self.loop_wall(t0, default, no_wheels)
        finally:
            self.t0 = None
            if self.exp.info['state'] in ('running', 'standing'):
                self.exp.set(state='stopped')

    def stopping(self, why):
        self.get_logger().error(f'stopping: {why}; the controllers go to damping')
        self.exp.set(state='stopped', reason=why)

    def loop_states(self, t0, default, no_wheels):
        """On every `every`-th joint_states message, as soon as it comes, with the IMU of its cycle.

        The command then reaches the controllers before their next cycle (`late` counts the ones
        that may not have: published later than a period minus LATE_MARGIN after the state's stamp).
        """
        log, st, js = self.get_logger(), self.stack, self.states
        count, due = js.count, None
        times, lags, late, skipped, inexact = [], [], 0, 0, 0
        while not self.stop.is_set():
            got = js.wait_next(count, self.max_input_age)
            if got is None:
                if not self.stop.is_set():
                    self.stopping(f'no joint_states for {self.max_input_age:.2f} s')
                return
            count = got
            due = count if due is None else due
            if count < due:
                continue
            skipped += count - due
            due = count + self.every
            stamp = js.stamp()
            t = time.perf_counter()
            if self.imu_source == 'imu':      # imu_sensor_broadcaster publishes in the same cycle
                deadline = time.time() + self.imu_wait
                while (self.imu_stamp or 0.0) < stamp - 1e-4 and time.time() < deadline:
                    time.sleep(0.0002)
                inexact += (self.imu_stamp or 0.0) < stamp - 1e-4
            age = self.inputs_age()
            if age > self.max_input_age:
                self.stopping(f'no joint_states or IMU for {age:.2f} s')
                return
            elapsed = time.time() - t0
            if elapsed < self.stand_time:
                st.publish(default, self.zeros, elapsed / self.stand_time * self.kp, self.kd, self.zeros, no_wheels)
            else:
                if self.exp.info['state'] == 'standing':
                    log.info('standing done: running the policy')
                    self.exp.set(state='running')
                got = self.step()
                if got is None:
                    return
                q_cmd, v = got
                st.publish(q_cmd, self.zeros, self.kp, self.kd, self.zeros, v)
                times.append(time.perf_counter() - t)
            lag = time.time() - stamp
            lags.append(lag)
            late += lag > self.period - LATE_MARGIN
            if len(lags) == 500:
                lags.sort()
                line = (f'state stamp to command out: median {1e3 * lags[250]:.2f} ms, p99 {1e3 * lags[495]:.2f} ms; '
                        f'{late} of 500 maybe too late for the next cycle; {skipped} states skipped; '
                        f'{inexact} without the IMU of their cycle')
                if times:
                    times.sort()
                    line += f'; policy step median {1e3 * times[len(times) // 2]:.2f} ms'
                log.info(line)
                times, lags, late, skipped, inexact = [], [], 0, 0, 0

    def loop_wall(self, t0, default, no_wheels):
        """Every 1/rate s of the computer's clock, on the newest state."""
        log, st, pol = self.get_logger(), self.stack, self.policy
        times = []
        i = 0
        while not self.stop.is_set():
            if not sleep_until(t0 + i / pol.rate, self.stop):
                return
            i += 1
            elapsed = time.time() - t0
            age = self.inputs_age()
            if age > self.max_input_age:
                why = f'no joint_states or IMU for {age:.2f} s'
                log.error(f'stopping: {why}; the controllers go to damping')
                self.exp.set(state='stopped', reason=why)
                return
            if elapsed < self.stand_time:
                ramp = elapsed / self.stand_time
                st.publish(default, self.zeros, ramp * self.kp, self.kd, self.zeros, no_wheels)
                continue
            if self.exp.info['state'] == 'standing':
                log.info('standing done: running the policy')
                self.exp.set(state='running')
            t = time.perf_counter()
            got = self.step()
            if got is None:
                return
            q_cmd, v = got
            st.publish(q_cmd, self.zeros, self.kp, self.kd, self.zeros, v)
            times.append(time.perf_counter() - t)
            if len(times) == 500:
                times.sort()
                log.info(f'policy step: median {1e3 * times[250]:.2f} ms, p99 {1e3 * times[495]:.2f} ms')
                times = []

    def loop_steps(self, default, no_wheels):
        """Every `every` physics steps, on that step's state and IMU (steps.py)."""
        log, sc = self.get_logger(), self.steps
        k_first, after = None, sc.latest[0]      # the first step computed comes after the motor models know
        times, skipped, inexact = [], 0, 0
        sc.arm(after)
        try:
            while not self.stop.is_set():
                # The simulation waits for the policy, so a slow frame is no danger: allow a second.
                got = sc.next_step(after, self.stop, STEP_TIMEOUT)
                if got is None:
                    if not self.stop.is_set():
                        why = f'no physics step for {STEP_TIMEOUT:g} s (is Isaac playing?)'
                        log.error(f'stopping: {why}; the controllers go to damping')
                        self.exp.set(state='stopped', reason=why)
                    return
                k, missed, exact, imu = got
                t = time.perf_counter()
                try:
                    if imu is None:
                        if self.inputs_age() > self.max_input_age:
                            why = f'no IMU for {self.max_input_age:.2f} s'
                            log.error(f'stopping: {why}; the controllers go to damping')
                            self.exp.set(state='stopped', reason=why)
                            return
                        imu = sc.imu[0]
                    self.imu = imu, time.time()
                    k_first = k if k_first is None else k_first
                    skipped += missed if k_first is not None else 0
                    inexact += not exact
                    after = k
                    elapsed = (k - k_first) / sc.hz
                    if elapsed < self.stand_time:
                        ramp = elapsed / self.stand_time
                        self.send(k, default, self.zeros, ramp * self.kp, self.kd, self.zeros, no_wheels)
                        continue
                    if self.exp.info['state'] == 'standing':
                        log.info('standing done: running the policy')
                        self.exp.set(state='running')
                    self.k_now = k
                    got = self.step()
                    if got is None:
                        return
                    q_cmd, v = got
                    self.send(k, q_cmd, self.zeros, self.kp, self.kd, self.zeros, v)
                    times.append(time.perf_counter() - t)
                finally:
                    sc.unpin()
                if len(times) == 500:
                    times.sort()
                    log.info(f'policy step: median {1e3 * times[250]:.2f} ms, p99 {1e3 * times[495]:.2f} ms; '
                             f'steps skipped {skipped}, without their own IMU {inexact}')
                    times, skipped, inexact = [], 0, 0
        finally:
            sc.release(after)


def main():
    # Ctrl-C (or experiment stop) raises KeyboardInterrupt instead of shutting ROS down at once, so
    # the worker still tells the motor models it stops (steps clock) before ROS goes.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = Runner()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (RuntimeError, ValueError, OSError) as e:
        if node is None:
            print(f'policy_runner: {e}', flush=True)
            raise SystemExit(1)
        raise
    finally:
        if node is not None:
            node.stop.set()
            node.thread.join(timeout=1.0)
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
