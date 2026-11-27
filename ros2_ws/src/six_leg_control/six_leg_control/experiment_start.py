"""Start every command source on the ROS domain at the same moment (docs/ARCHITECTURE.md 5.7).

    ros2 run six_leg_control experiment_start              # start in 1 s
    ros2 run six_leg_control experiment_start --delay 2
    ros2 run six_leg_control experiment_start --status     # only list the sources

Listens on /experiment/ready until every source it found (on every machine) has announced itself
twice and no new one has turned up for a second (at most --wait s), lists them with their files
and states, then publishes a start time T = now + delay on /experiment/start, once every source
listens to it. Each source starts at T by its own clock. The sources don't have to run the same
files; it says when they differ. It also shows each source's clock offset plus network latency
(the quickest its announcements arrived): more than a few ms means the clocks aren't synced
(chrony) or the network is slow, and the sources won't start together.
"""
import argparse
import json
import os
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .experiment import QOS, READY_QOS, READY_TOPIC, START_TOPIC

OFFSET_WARN = 0.005    # s


def fmt_time(t):
    return time.strftime('%H:%M:%S', time.localtime(t)) + f'.{int(t % 1 * 1000):03d}'


class Starter(Node):
    def __init__(self):
        super().__init__('experiment_start')
        self.sources = {}    # (host, node) -> newest announcement
        self.offsets = {}    # (host, node) -> [receive time - send time]
        self.create_subscription(String, READY_TOPIC, self.on_ready, READY_QOS)
        self.pub = self.create_publisher(String, START_TOPIC, QOS)
        self.last_new = time.time()

    def on_ready(self, msg):
        now = time.time()
        try:
            info = json.loads(msg.data)
            name = (str(info.get('host', '?')), info['node'])
        except (ValueError, KeyError, TypeError):
            return
        if name not in self.sources:
            self.last_new = now
        self.sources[name] = info
        self.offsets.setdefault(name, []).append(now - float(info.get('stamp', now)))

    def offset(self, name):
        """Clock offset + latency: the quickest arrival. The first may be a kept old one (READY_QOS)."""
        o = self.offsets.get(name, [])
        return min(o) if len(o) >= 2 else float('nan')

    def gather(self, longest):
        start = time.time()
        while time.time() - start < longest:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.time()
            if (now - start > 1.0 and self.sources and now - self.last_new > 1.0
                    and all(len(self.offsets[n]) >= 2 for n in self.sources)):
                return

    def wait_listeners(self, count, longest=3.0):
        end = time.time() + longest
        while self.pub.get_subscription_count() < count and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def listen(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def table(self):
        lines = []
        for name in sorted(self.sources):
            s = self.sources[name]
            node = s['node']
            files = ', '.join(f'{f["name"]} ({f["sha256"][:12]})' for f in s.get('files', []))
            off = self.offset(name)
            extra = ''
            if s.get('start_torque') is not None and s.get('max_start_torque'):
                over = s['start_torque'] > s['max_start_torque']
                extra = f'  start torque {s["start_torque"]:.1f} N*m' + (' > max: it would refuse' if over else '')
            if s.get('reason'):
                extra += f'  ({s["reason"]})'
            lines.append(f'  {node:28s} {s.get("host", "?"):12s} {s.get("kind", "?"):8s} {s.get("state", "?"):8s}'
                         f' clock+network {1000 * off:+6.1f} ms  {files}{extra}')
        return lines


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--delay', type=float, default=1.0, help='s from now to the start (default 1)')
    ap.add_argument('--wait', type=float, default=8.0, help='longest s to listen for sources first (default 8)')
    ap.add_argument('--status', action='store_true', help='only list the sources')
    args = ap.parse_args()

    rclpy.init()
    node = Starter()
    try:
        domain = os.environ.get('ROS_DOMAIN_ID', '0')
        node.gather(args.wait)
        if not node.sources:
            print(f'No command sources on ROS domain {domain}. Start them first '
                  '(ros2 run six_leg_control experiment play <file> or policy <file>).')
            raise SystemExit(1)
        print(f'Command sources on ROS domain {domain}:')
        print('\n'.join(node.table()))
        offsets = {n: node.offset(n) for n in node.sources}
        slow = [f'{n[1]} ({n[0]})' for n, o in offsets.items() if abs(o) > OFFSET_WARN]
        if slow:
            print(f'Warning: clock offset + network latency over {1000 * OFFSET_WARN:.0f} ms for '
                  f'{", ".join(slow)}: sync the clocks (chrony) or use a wired network, or they '
                  'won\'t start together.')
        kinds = {s.get('kind') for s in node.sources.values()}
        files = {tuple(f['sha256'] for f in s.get('files', [])) for s in node.sources.values()}
        if len(kinds) > 1 or len(files) > 1:
            print('Note: the sources run different files (fine when comparing models or policies).')
        busy = [f'{n[1]} ({n[0]})' for n, s in node.sources.items() if s.get('state') in ('running', 'standing')]
        if busy:
            print(f'Note: {", ".join(busy)} still running: it will ignore this start.')
        if args.status:
            return

        node.wait_listeners(len(node.sources))
        t = time.time() + args.delay
        exp_id = time.strftime('%Y%m%d-%H%M%S')
        msg = String(data=json.dumps({'t': t, 'id': exp_id}))
        print(f'Starting experiment {exp_id} at {fmt_time(t)} (in {args.delay:g} s).')
        for _ in range(3):                 # the sources ignore repeats of the same id
            node.pub.publish(msg)
            node.listen(0.05)
        node.listen(max(0.0, t - time.time()) + 1.2)
        print('\n'.join(node.table()))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
