#!/usr/bin/env python3
"""Announce this robot stack on /six_leg/stacks, for `ros2 run six_leg_control experiment` in the dev
container: it starts command sources only for the stacks of its own machine, and needs each one's
namespace, hardware and whether it mirrors the robot's commands.

    ros2 run six_leg_control experiment status        (bringup.launch.py starts this node)

One std_msgs/String of JSON, kept for late joiners (transient local) while the stack runs:
host (the machine: the containers use the host's network and so its hostname), namespace
(/ or /sim), hardware (real, mock or isaac), mirror, joints, lidars, cameras, tofs, mega (whether the Arduino
Mega runs: both GPS and the six IR). The topic is absolute, so one
subscription on a ROS domain sees every stack on it.
"""
import json
import socket
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

TOPIC = '/six_leg/stacks'
QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class StackInfo(Node):
    def __init__(self):
        super().__init__('stack_info')
        p = lambda name, default: self.declare_parameter(name, default).value
        info = {'host': socket.gethostname(), 'namespace': self.get_namespace(),
                'hardware': p('hardware', 'real'), 'mirror': bool(p('mirror', False)),
                'joints': p('joints', 'all'), 'lidars': [n for n in p('lidars', ['']) if n],
                'cameras': [n for n in p('cameras', ['']) if n],
                'tofs': [n for n in p('tofs', ['']) if n], 'mega': bool(p('mega', False)),
                'started': time.time()}
        self.pub = self.create_publisher(String, TOPIC, QOS)
        self.pub.publish(String(data=json.dumps(info)))
        self.get_logger().info(f'{TOPIC}: {info}')


def main():
    rclpy.init()
    node = StackInfo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
