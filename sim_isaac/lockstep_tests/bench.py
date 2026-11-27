"""Lockstep benchmark against Isaac Sim's isaacsim.ros2.sim_control (simulation_interfaces).

1. step_simulation with 2 and 10 frames: wall time per call, sim time and joint_states per call.
2. simulate_steps action with 1 frame.
3. A lockstep loop in torque mode: drive kp = kd = 0, a PD torque computed out here each step
   from the latest /isaac/joint_states, sent as effort, then one step. Holds the pose the robot
   is in when the loop starts (it lies on the ground: the point is speed and stability).

Run (docs/ARCHITECTURE.md 6.1):
  1. Isaac Sim started without the system ROS 2 sourced, with ROS_DOMAIN_ID set to the containers'
     domain; Extension Manager: enable isaacsim.ros2.sim_control. Open sim_isaac/scene_lockstep.usda
     and do NOT press Play (stepping needs it paused).
  2. docker/scripts/dev.sh, then in the dev container:
       apt-get update && apt-get install -y ros-jazzy-simulation-interfaces
       python3 /sim_isaac/lockstep_tests/bench.py [kp kd]
"""
import math
import statistics
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from simulation_interfaces.action import SimulateSteps
from simulation_interfaces.srv import GetSimulationState, StepSimulation

KP, KD = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0, float(sys.argv[2]) if len(sys.argv) > 2 else 1.0


class Bench(Node):
    def __init__(self):
        super().__init__('lockstep_bench')
        self.js = None
        self.n_js = 0
        self.create_subscription(JointState, '/isaac/joint_states', self.on_js, 100)
        self.step_cli = self.create_client(StepSimulation, '/step_simulation')
        self.state_cli = self.create_client(GetSimulationState, '/get_simulation_state')
        self.steps_act = ActionClient(self, SimulateSteps, '/simulate_steps')
        self.cmd_pub = self.create_publisher(JointState, '/isaac/joint_command', 10)
        self.gain_pub = self.create_publisher(JointState, '/isaac/joint_gains', 10)

    def on_js(self, m):
        self.js = m
        self.n_js += 1

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.001)

    def call(self, cli, req, timeout=20.0):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def step(self, frames):
        r = self.call(self.step_cli, StepSimulation.Request(steps=frames))
        return r is not None and r.result.result == 1

    def steps_action(self, frames):
        goal = SimulateSteps.Goal(steps=frames)
        f = self.steps_act.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, f, timeout_sec=20.0)
        gh = f.result()
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=20.0)
        return rf.result().result.result.result == 1

    def stamp(self):
        return None if self.js is None else self.js.header.stamp.sec + self.js.header.stamp.nanosec * 1e-9


def timed(n, f, node):
    walls, dsim, njs = [], [], []
    for _ in range(n):
        s0, c0 = node.stamp(), node.n_js
        t0 = time.monotonic()
        ok = f()
        walls.append(time.monotonic() - t0)
        node.spin_for(0.01)   # collect the joint_states published during the frames
        s1 = node.stamp()
        if s0 is not None and s1 is not None:
            dsim.append(s1 - s0)
        njs.append(node.n_js - c0)
        if not ok:
            print('   call failed', flush=True)
    return statistics.median(walls), (statistics.median(dsim) if dsim else float('nan')), statistics.median(njs)


def main():
    rclpy.init()
    n = Bench()
    for cli, name in ((n.step_cli, 'step_simulation'), (n.state_cli, 'get_simulation_state')):
        if not cli.wait_for_service(timeout_sec=30):
            sys.exit(f'no /{name} service: is isaacsim.ros2.sim_control enabled?')
    st = n.call(n.state_cli, GetSimulationState.Request())
    from simulation_interfaces.msg import SimulationState as SS
    names_ = {getattr(SS, k): k for k in dir(SS) if k.startswith('STATE_')}
    print('simulation state', names_.get(st.state.state, st.state.state), flush=True)
    for i in range(10):          # the first steps start the physics and the ROS graph
        r = n.call(n.step_cli, StepSimulation.Request(steps=10))
        n.spin_for(0.3)
        print(f'warm-up step {i}: result {r.result.result} {r.result.error_message!r}, '
              f'joint_states so far {n.n_js}', flush=True)
        if n.js is not None:
            break
    if n.js is None:
        sys.exit('no /isaac/joint_states')
    print(f'{len(n.js.name)} joints', flush=True)

    for frames in (2, 10):
        w, ds, nj = timed(20, lambda: n.step(frames), n)
        print(f'step_simulation({frames}): {w*1e3:6.1f} ms per call, sim {ds*1e3:6.1f} ms, '
              f'{nj} joint_states per call', flush=True)
    if n.steps_act.wait_for_server(timeout_sec=5):
        w, ds, nj = timed(20, lambda: n.steps_action(1), n)
        print(f'simulate_steps(1):   {w*1e3:6.1f} ms per call, sim {ds*1e3:6.1f} ms, '
              f'{nj} joint_states per call', flush=True)

    # Torque mode: drive gains 0, the PD out here.
    names = list(n.js.name)
    g = JointState(name=names, position=[0.0] * len(names), velocity=[0.0] * len(names),
                   effort=[1000.0] * len(names))
    for _ in range(3):
        n.gain_pub.publish(g)
        n.spin_for(0.02)
    def loop(label, step_once, iters=100):
        q_ref = dict(zip(n.js.name, n.js.position))
        t0 = time.monotonic()
        s0 = n.stamp()
        worst = {}
        for _ in range(iters):
            q = dict(zip(n.js.name, n.js.position))
            dq = dict(zip(n.js.name, n.js.velocity))
            tau = [KP * (q_ref[j] - q[j]) - KD * dq[j] for j in names]
            n.cmd_pub.publish(JointState(name=names, position=[q[j] for j in names],
                                         velocity=[0.0] * len(names), effort=tau))
            n.spin_for(0.002)        # let the command arrive before the step
            step_once()
            n.spin_for(0.005)
            for j in names:
                worst[j] = max(worst.get(j, 0.0), abs(q[j] - q_ref[j]))
            if any(math.isnan(v) for v in n.js.position):
                print('NaN in joint states', flush=True)
                break
        wall = time.monotonic() - t0
        sim = n.stamp() - s0
        top = sorted(worst.items(), key=lambda kv: -kv[1])[:4]
        print(f'lockstep loop ({label}, PD kp {KP} kd {KD} outside Isaac): {iters / wall:5.1f} '
              f'loops/s, sim {sim:.3f} s in wall {wall:.2f} s ({sim / wall:.2f}x real time); '
              f'largest |q - q_ref|: ' + ', '.join(f'{j} {v:.3f}' for j, v in top), flush=True)

    loop('step_simulation 2 frames', lambda: n.step(2))
    loop('simulate_steps 1 frame', lambda: n.steps_action(1))
    # Back to drive PD so the scene is as it was.
    n.gain_pub.publish(JointState(name=names, position=[20.0] * len(names),
                                  velocity=[1.0] * len(names), effort=[1000.0] * len(names)))
    n.spin_for(0.1)


if __name__ == '__main__':
    main()
