"""Connect the robot's ROS domain and the simulation's, for a sim-vs-real comparison (docs/ARCHITECTURE.md 5.7).

    ros2 run six_leg_control experiment pair    (on either machine; Ctrl-C disconnects)
    ros2 run six_leg_control pair_bridge --ros-args -p robot_domain:=1 -p sim_domain:=2

The robot (the AIPC) and the simulation (the desktop) each run on their own ROS domain and never
see each other: the robot runs with no desktop at all (design principle 7). For a comparison, this
process joins both domains and passes on only what the experiment needs:

  /experiment/ready, /experiment/start   both ways: one experiment_start lists and starts the
                                         sources of both domains

Nothing else crosses, /cmd_vel neither: each side's policy follows the velocity command of its
own domain. Otherwise each machine records its own stacks (experiment record) and the 200 Hz
loops stay where they are. A message it passes on gets "relayed": true in its JSON, so it never
comes back. Both domains are reached the usual way (ROS_STATIC_PEERS when multicast is blocked).
"""
import json
import threading
import time

import rclpy
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from .experiment import QOS, READY_QOS, READY_TOPIC, START_TOPIC


class Side:
    def __init__(self, name, domain):
        self.name, self.domain = name, domain
        self.context = Context()
        rclpy.init(context=self.context, domain_id=domain,
                   signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node(f'pair_bridge_{name}', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.spin, daemon=True)

    def spin(self):
        try:
            self.executor.spin()
        except (ExternalShutdownException, rclpy.executors.ShutdownException):
            pass

    def close(self):
        self.executor.shutdown(timeout_sec=1.0)
        self.node.destroy_node()
        rclpy.try_shutdown(context=self.context)


def main():
    # The two domains come as parameters of a throwaway node on the default domain.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    params = rclpy.create_node('pair_bridge_params')
    robot_domain = int(params.declare_parameter('robot_domain', 1).value)
    sim_domain = int(params.declare_parameter('sim_domain', 2).value)
    params.destroy_node()
    rclpy.try_shutdown()
    if robot_domain == sim_domain:
        print(f'pair_bridge: the robot and the simulation are both on ROS domain {robot_domain}: '
              'nothing to connect (they already see each other)', flush=True)
        raise SystemExit(1)

    robot, sim = Side('robot', robot_domain), Side('sim', sim_domain)
    counts = {}

    def relay_json(src, dst_pub):
        def on_msg(msg):
            try:
                data = json.loads(msg.data)
            except ValueError:
                return
            if not isinstance(data, dict) or data.get('relayed'):
                return                       # one this process passed on: don't send it back
            data['relayed'] = True
            dst_pub.publish(String(data=json.dumps(data)))
            key = (src.name, dst_pub.topic_name)
            counts[key] = counts.get(key, 0) + 1
        return on_msg

    for topic, qos in ((READY_TOPIC, READY_QOS), (START_TOPIC, QOS)):
        to_sim = sim.node.create_publisher(String, topic, qos)
        to_robot = robot.node.create_publisher(String, topic, qos)
        robot.node.create_subscription(String, topic, relay_json(robot, to_sim), qos)
        sim.node.create_subscription(String, topic, relay_json(sim, to_robot), qos)

    for side in (robot, sim):
        side.thread.start()
    print(f'pair_bridge: robot (ROS domain {robot_domain}) <-> simulation (ROS domain {sim_domain}): '
          f'{READY_TOPIC} and {START_TOPIC} both ways. Ctrl-C disconnects.',
          flush=True)
    try:
        last = time.time()
        while True:
            time.sleep(0.5)
            if time.time() - last >= 10.0 and counts:
                last = time.time()
                print('pair_bridge: passed on ' + ', '.join(
                    f'{n} {t} from the {s}' for (s, t), n in sorted(counts.items())), flush=True)
                counts.clear()
    except KeyboardInterrupt:
        pass
    finally:
        for side in (robot, sim):
            side.close()
        print('pair_bridge: disconnected', flush=True)


if __name__ == '__main__':
    main()
