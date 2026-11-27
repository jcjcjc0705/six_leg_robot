"""The robot stack a command source drives: its controllers and their joints, asked over ROS.

The source runs in the stack's namespace (/ for the real robot or mock, /sim for the Isaac copy)
and asks that stack's controller_manager which controllers are active and each controller for
its `joints` parameter. So it works for any wired joints (the bench, the whole robot) without
repeating the bring-up's joint lists, and it sends each controller exactly its own joints,
which mit_controller requires.
"""
import numpy as np
import rclpy
from controller_manager_msgs.srv import ListControllers
from mit_msgs.msg import MitCommand
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import Float64MultiArray

MIT_TYPE = 'mit_controller/MitController'
WHEEL_TYPE = 'forward_command_controller/ForwardCommandController'


class Stack:
    """The active mit_controllers and the wheel_controller of the stack in the node's namespace.

    dm_joints and wheel_joints list every commanded joint; publish() takes arrays in that order.
    With publishers=False it only finds the controllers: open() creates the command publishers
    when the node takes over, close() removes them again, so a node that only watches doesn't count
    as a command source (six_leg_bringup's joint_tui works the same way).
    """

    def __init__(self, node, timeout=10.0, publishers=True):
        self.node = node
        self.timeout = timeout
        self.mit = []          # (controller name, its joints, publisher or None, index into dm_joints)
        self.wheel = None      # (name, joints, publisher or None, index into wheel_joints) or None
        self.dm_joints = []
        self.wheel_joints = []
        self._discover()
        if publishers:
            self.open()

    def _call(self, srv_type, name, request):
        client = self.node.create_client(srv_type, name)
        try:
            if not client.wait_for_service(timeout_sec=self.timeout):
                raise RuntimeError(f'{client.srv_name} not found: is the robot stack running in '
                                   f'namespace {self.node.get_namespace()}?')
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=self.timeout)
            if future.result() is None:
                raise RuntimeError(f'{client.srv_name}: no answer')
            return future.result()
        finally:
            self.node.destroy_client(client)

    def _joints_of(self, controller):
        reply = self._call(GetParameters, f'{controller}/get_parameters', GetParameters.Request(names=['joints']))
        joints = list(reply.values[0].string_array_value) if reply.values else []
        if not joints:
            raise RuntimeError(f'{controller} has no joints parameter')
        return joints

    def _discover(self):
        reply = self._call(ListControllers, 'controller_manager/list_controllers', ListControllers.Request())
        active = [c for c in reply.controller if c.state == 'active']
        for c in sorted(active, key=lambda c: c.name):
            if c.type == MIT_TYPE:
                joints = self._joints_of(c.name)
                index = np.arange(len(self.dm_joints), len(self.dm_joints) + len(joints))
                self.dm_joints += joints
                self.mit.append((c.name, joints, None, index))
            elif c.type == WHEEL_TYPE and c.name == 'wheel_controller':
                joints = self._joints_of(c.name)
                self.wheel_joints = joints
                self.wheel = (c.name, joints, None, np.arange(len(joints)))
        if not self.mit and self.wheel is None:
            raise RuntimeError(f'no active mit_controller or wheel_controller in {self.node.get_namespace()}')

    def describe(self):
        parts = [f'{name} ({len(joints)})' for name, joints, _, _ in self.mit]
        if self.wheel:
            parts.append(f'wheel_controller ({len(self.wheel_joints)})')
        return ', '.join(parts)

    def open(self):
        """Create the command publishers (one per controller)."""
        self.mit = [(name, joints, pub or self.node.create_publisher(MitCommand, f'{name}/commands', 10), i)
                    for name, joints, pub, i in self.mit]
        if self.wheel and self.wheel[2] is None:
            name, joints, _, i = self.wheel
            self.wheel = (name, joints, self.node.create_publisher(Float64MultiArray, f'{name}/commands', 10), i)

    def close(self):
        """Remove the command publishers: the controllers go to damping after their timeout."""
        for _, _, pub, _ in self.mit:
            if pub is not None:
                self.node.destroy_publisher(pub)
        self.mit = [(name, joints, None, i) for name, joints, _, i in self.mit]
        if self.wheel and self.wheel[2] is not None:
            self.node.destroy_publisher(self.wheel[2])
            self.wheel = self.wheel[:2] + (None,) + self.wheel[3:]

    @property
    def is_open(self):
        return any(pub is not None for _, _, pub, _ in self.mit) or bool(self.wheel and self.wheel[2])

    def topics(self):
        ns = self.node.get_namespace().rstrip('/')
        names = [name for name, _, _, _ in self.mit] + ([self.wheel[0]] if self.wheel else [])
        return [f'{ns}/{name}/commands' for name in names]

    def other_publishers(self):
        """Command topics that something else also publishes to (mirror_commands, another source)."""
        own = 1 if self.is_open else 0
        return [t for t in self.topics() if self.node.count_publishers(t) > own]

    def publish(self, q, dq, kp, kd, tau, v):
        """q, dq, kp, kd, tau: arrays over dm_joints; v: wheel speeds (rad/s) over wheel_joints."""
        stamp = self.node.get_clock().now().to_msg()
        for _, joints, pub, i in self.mit:
            msg = MitCommand()
            msg.header.stamp = stamp
            msg.joint_names = joints
            msg.position = q[i].tolist()
            msg.velocity = dq[i].tolist()
            msg.kp = kp[i].tolist()
            msg.kd = kd[i].tolist()
            msg.effort = tau[i].tolist()
            pub.publish(msg)
        if self.wheel:
            self.wheel[2].publish(Float64MultiArray(data=np.asarray(v, float).tolist()))
