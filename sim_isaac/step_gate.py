# The step gate (等指令節點) of scene_gate.usda (docs/ARCHITECTURE.md 6.1).
#
# make_scene.py --gate puts this file into the scene as a ScriptNode, inline, with the CONFIG block
# filled in: edit it here and run make_scene.py --gate again. When Isaac opens the scene, answer Yes
# to the ScriptNode warning (as for MitGains), then press Play.
#
# Before every physics step (PhysX pre-step callback, 200 Hz) it
#   1. reads the joints and the root (tensor API) and publishes them with the step number k on
#      <PREFIX>/step_state: [k, t, q..., dq..., root position xyz, orientation xyzw, linear and
#      angular velocity (world)], joints in the order of <PREFIX>/step_names (JSON, latched);
#   2. waits for <PREFIX>/step_command to answer k: [k, effort..., damping...], from the motor model
#      node of the robot stack (isaac_sim_hardware's motor_model_node.py);
#   3. applies the efforts (actuation forces) and the dampings (drive damping; drive stiffness is
#      0), and lets PhysX take the step.
# Every STATE_EVERY steps it also publishes <PREFIX>/joint_states for isaac_sim_hardware (100 Hz,
# effort = the applied torque); in this scene it replaces the graph's joint state publisher.
#
# No answer within TIMEOUT: the step gets zero torque and DAMPING on every joint. After MISSING
# unanswered steps in a row the gate stops waiting and runs on like that (the robot sags, as the
# real one does when its controllers time out), and it waits again as soon as answers come back.
#
# Timeline: the scene has physics at PHYSICS_HZ and FRAME_HZ time codes per second. While it plays,
# this sets FRAME_HZ frames per second, one tick per frame and the main loop's rate limit to
# FRAME_HZ, so a frame is PHYSICS_HZ / FRAME_HZ physics steps and the simulation runs at 1x; the
# rate limit is put back when the scene closes. Every REPORT_EVERY s it prints a status line.
import json
import time

import carb
import numpy as np
import omni.physics.tensors as tensors
import omni.timeline
from omni.physx import get_physx_interface

# --- CONFIG (make_scene.py --gate writes this block) ---
DOMAIN = 1
PREFIX = '/isaac'
ROOT = '/test04/base_link'
PHYSICS_HZ = 200
FRAME_HZ = 40
# --- end CONFIG ---

TIMEOUT = 0.05        # s to wait for an answer
MISSING = 20          # unanswered steps in a row before the gate stops waiting
DAMPING = 1.0         # N*m*s/rad on every joint for a step without an answer
STATE_EVERY = 2       # <PREFIX>/joint_states every 2 steps: 100 Hz
REPORT_EVERY = 5.0    # s of wall time between status lines
RATE_LIMIT = '/app/runLoops/main/rateLimitEnabled'
RATE_FREQUENCY = '/app/runLoops/main/rateLimitFrequency'


def say(text):
    print(f'[step_gate] {text}', flush=True)


class Gate:
    def __init__(self):
        import rclpy
        from builtin_interfaces.msg import Time
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float64MultiArray, String

        self.Time, self.JointState, self.Array, self.String = Time, JointState, Float64MultiArray, String
        self.ctx = rclpy.Context()
        rclpy.init(context=self.ctx, domain_id=DOMAIN)
        self.node = rclpy.create_node('step_gate', context=self.ctx)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_state = self.node.create_publisher(Float64MultiArray, PREFIX + '/step_state', 1)
        self.pub_names = self.node.create_publisher(String, PREFIX + '/step_names', latched)
        self.pub_joints = self.node.create_publisher(JointState, PREFIX + '/joint_states', 10)
        self.cmd = None
        self.node.create_subscription(Float64MultiArray, PREFIX + '/step_command', self.on_command, 1)

        self.sim_view = self.art = None
        self.sub = get_physx_interface().subscribe_physics_on_step_events(self.on_step, True, 0)
        settings = carb.settings.get_settings()
        self.saved_rate = (settings.get(RATE_LIMIT), settings.get(RATE_FREQUENCY))
        say(f'domain {DOMAIN}, {PREFIX}/step_state -> {PREFIX}/step_command, articulation {ROOT}')

    def on_command(self, msg):
        self.cmd = msg.data

    def close(self):
        self.sub = None
        settings = carb.settings.get_settings()
        enabled, frequency = self.saved_rate
        if enabled is not None:
            settings.set_bool(RATE_LIMIT, bool(enabled))
        if frequency is not None:
            settings.set_int(RATE_FREQUENCY, int(frequency))
        try:
            self.node.destroy_node()
            self.ctx.try_shutdown()
        except Exception:
            pass

    def ensure_view(self):
        """Once per Play (the view of the previous one is invalid after Stop)."""
        if self.sim_view is not None and self.sim_view.is_valid:
            return
        self.art = None
        sim_view = tensors.create_simulation_view('numpy')
        art = sim_view.create_articulation_view(ROOT)
        if art is None or art.count == 0:
            say(f'no articulation at {ROOT}')
            return
        n = art.shared_metatype.dof_count
        self.n = n
        self.names = list(art.shared_metatype.dof_names)
        self.idx = np.arange(art.count, dtype=np.int32)
        self.zero = np.zeros((1, n), np.float32)
        self.damp = np.full((1, n), DAMPING, np.float32)
        art.set_dof_stiffnesses(self.zero, self.idx)          # torque mode: no PD in the drive
        art.set_dof_dampings(self.damp, self.idx)
        self.k = 0
        self.waiting = True
        self.missing = 0
        self.cmd = None
        self.bad_length = False
        self.report_at = (time.time(), 0, 0, 0.0)               # wall time, k, timeouts, waited s
        self.timeouts = 0
        self.waited = 0.0
        self.pub_names.publish(self.String(data=json.dumps(self.names)))

        tl = omni.timeline.get_timeline_interface()
        tl.set_target_framerate(FRAME_HZ)
        tl.set_ticks_per_frame(1)
        settings = carb.settings.get_settings()
        settings.set_bool(RATE_LIMIT, True)
        settings.set_int(RATE_FREQUENCY, FRAME_HZ)
        self.sim_view, self.art = sim_view, art
        say(f'playing: {n} joints, physics {PHYSICS_HZ} Hz, {FRAME_HZ} frames/s, '
            f'{PHYSICS_HZ // FRAME_HZ} steps per frame')

    def on_step(self, dt):
        art = self.art
        if art is None or not self.sim_view.is_valid:
            return
        n, k = self.n, self.k
        q = art.get_dof_positions()[0]
        dq = art.get_dof_velocities()[0]
        root = art.get_root_transforms()[0]
        twist = art.get_root_velocities()[0]
        self.pub_state.publish(self.Array(data=[float(k), k / PHYSICS_HZ] + q.tolist() + dq.tolist()
                                          + root.tolist() + twist.tolist()))
        t0 = time.perf_counter()
        deadline = t0 + (TIMEOUT if self.waiting else 0.0)
        got = None
        while True:
            c = self.cmd
            if c is not None and int(c[0]) == k:
                got = c
                break
            left = deadline - time.perf_counter()
            if left <= 0:
                break
            self.ex.spin_once(timeout_sec=min(left, 0.002))
        if not self.waiting:
            self.ex.spin_once(timeout_sec=0.0)          # keep reading, to see answers come back
        self.waited += time.perf_counter() - t0

        if got is not None and len(got) != 1 + 2 * n:
            if not self.bad_length:
                say(f'step_command has {len(got)} values, expected {1 + 2 * n}: ignored')
                self.bad_length = True
            got = None
        if got is not None:
            tau = np.asarray(got[1:1 + n], np.float32)[None, :]
            damp = np.asarray(got[1 + n:], np.float32)[None, :]
            self.missing = 0
        else:
            tau, damp = self.zero, self.damp
            self.timeouts += 1
            self.missing += 1
            if self.waiting and self.missing >= MISSING:
                self.waiting = False
                say(f'no answer for {MISSING} steps: running on with damping, without waiting '
                    '(is the robot stack with hardware:=isaac running?)')
        if not self.waiting:
            c = self.cmd
            if c is not None and int(c[0]) >= k - 1:      # answering again (one step late)
                self.waiting = True
                say('answers are back: waiting for every step again')
        art.set_dof_actuation_forces(tau, self.idx)
        art.set_dof_dampings(damp, self.idx)

        if k % STATE_EVERY == 0:
            t = k / PHYSICS_HZ
            msg = self.JointState()
            msg.header.stamp = self.Time(sec=int(t), nanosec=int(round((t % 1) * 1e9)) % 1000000000)
            msg.name = self.names
            msg.position = q.tolist()
            msg.velocity = dq.tolist()
            msg.effort = tau[0].tolist()
            self.pub_joints.publish(msg)
        self.k = k + 1

    def report(self):
        if self.art is None:
            return
        now = time.time()
        t_last, k_last, timeouts_last, waited_last = self.report_at
        if now - t_last < REPORT_EVERY:
            return
        steps = self.k - k_last
        speed = steps / PHYSICS_HZ / (now - t_last)
        wait_ms = 1000 * (self.waited - waited_last) / max(1, steps)
        say(f'{speed:.2f}x real time, {steps} steps, {self.timeouts - timeouts_last} without an answer, '
            f'{wait_ms:.2f} ms waiting per step' + ('' if self.waiting else ' (not waiting: no models)'))
        self.report_at = (now, self.k, self.timeouts, self.waited)


def setup(db):
    db.per_instance_state.gate = None


def cleanup(db):
    gate = getattr(db.per_instance_state, 'gate', None)
    if gate is not None:
        gate.close()
    db.per_instance_state.gate = None


def compute(db):
    st = db.per_instance_state
    try:
        if getattr(st, 'gate', None) is None:
            st.gate = Gate()
        st.gate.ensure_view()
        st.gate.report()
    except Exception as e:
        db.log_error(f'step_gate: {e}')
        return False
    return True
