#!/usr/bin/env python3
"""Copy the robot's controller commands to a second, namespaced copy of the stack.

Used in "both" mode (docs/ARCHITECTURE.md 5.7): the real robot runs un-namespaced and Isaac Sim
runs the same bring-up under /sim. This node runs in the /sim copy. For each controller in the
`controllers` parameter it subscribes to /<controller>/commands, the topic feature programs
publish to and the real controllers read, and republishes every message unchanged on
<controller>/commands in its own namespace (/sim/<controller>/commands). Messages are passed on
serialized, so the type only has to be known to match the topic.
"""
import rclpy
from mit_msgs.msg import MitCommand
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float64MultiArray

# controller name prefix -> its command message
TYPES = {'mit_controller': MitCommand, 'wheel_controller': Float64MultiArray}


class MirrorCommands(Node):
    def __init__(self):
        super().__init__('mirror_commands')
        if self.get_namespace() == '/':
            # Source and destination would be the same topic: every message would loop forever.
            raise RuntimeError('mirror_commands must run in a namespace (e.g. /sim)')
        names = self.declare_parameter('controllers', Parameter.Type.STRING_ARRAY).value
        self.subs = []
        for name in names:
            msg_type = next((t for prefix, t in TYPES.items() if name.startswith(prefix)), None)
            if msg_type is None:
                self.get_logger().warn(f'{name}: unknown controller type, not mirrored')
                continue
            pub = self.create_publisher(msg_type, f'{name}/commands', 10)
            self.subs.append(self.create_subscription(
                msg_type, f'/{name}/commands', pub.publish, 10, raw=True))
            self.get_logger().info(f'/{name}/commands -> {pub.topic_name}')


def main():
    rclpy.init()
    node = MirrorCommands()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
