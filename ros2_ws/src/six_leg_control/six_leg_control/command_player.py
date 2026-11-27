"""Play a command sequence file on one robot stack, from the start time /experiment/start names.

    ros2 run six_leg_control command_player --ros-args -p file:=/experiments/x.csv              # robot or mock
    ros2 run six_leg_control command_player --ros-args -r __ns:=/sim -p file:=/experiments/x.csv  # Isaac copy

(ros2 run six_leg_control experiment play does this for every stack on the machine.) Open loop: the
same file on every stack gives every stack the same commands, row by row, with nothing but the
start time crossing the network (docs/ARCHITECTURE.md 5.7). The file format is in sequence.py.

Parameters:
  file              the sequence (CSV)
  rate              Hz at which the row in force is sent (default 200; the controllers run at 100)
  max_start_torque  N*m. At the start, the first row's MIT torque at the current joint state
                    (kp*(q*-q) + kd*(dq*-dq) + tau) must stay under this on every joint, or the
                    player doesn't start: a first row far from the pose would make the joint
                    jump. Ramp kp in from 0 at the start of the file instead. 0 = no check.
  on_end            hold: keep sending the last row (default); stop: stop sending, and the
                    controllers go to damping after their 0.5 s timeout.

After the end it can be started again (from row 0) by another /experiment/start.
"""
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .experiment import Experiment, JointStates, quiet_after_shutdown, sleep_until, start_torque
from .sequence import Sequence
from .stack import Stack


class Player(Node):
    def __init__(self):
        super().__init__('command_player')
        self.file = self.declare_parameter('file', '').value
        self.rate = float(self.declare_parameter('rate', 200.0).value)
        self.max_start_torque = float(self.declare_parameter('max_start_torque', 5.0).value)
        self.on_end = self.declare_parameter('on_end', 'hold').value
        if not self.file:
            raise RuntimeError('set the file parameter (-p file:=/experiments/<name>.csv)')
        if self.on_end not in ('hold', 'stop'):
            raise RuntimeError('on_end must be hold or stop')

        self.seq = Sequence(self.file)
        self.stack = Stack(self)
        (self.q, self.dq, self.kp, self.kd, self.tau), self.v, unused = self.seq.bind(
            self.stack.dm_joints, self.stack.wheel_joints)
        log = self.get_logger()
        log.info(f'{self.file}: {len(self.seq.t)} rows, {self.seq.duration:.2f} s; '
                 f'controllers {self.stack.describe()}')
        if unused:
            log.warn(f'not on this stack, not played: {", ".join(unused)}')

        self.states = JointStates(self)
        self.stop = threading.Event()
        self.pending = None        # (start time, experiment id) from /experiment/start
        self.t0 = None             # start time of the run being played
        self.exp = Experiment(self, 'sequence', [self.file], self.on_start)
        self.exp.set(state='ready', joints=len(self.stack.dm_joints) + len(self.stack.wheel_joints),
                     duration=self.seq.duration, max_start_torque=self.max_start_torque)
        self.create_timer(1.0, self.report_start_torque)
        self.thread = threading.Thread(target=quiet_after_shutdown(self.worker), daemon=True)
        self.thread.start()
        log.info('ready: waiting for /experiment/start (ros2 run six_leg_control experiment start)')

    def current_start_torque(self):
        if self.states.age() > 0.5 or not self.stack.dm_joints:
            return None
        q, dq = self.states.get(self.stack.dm_joints)
        return start_torque(self.q[0], self.dq[0], self.kp[0], self.kd[0], self.tau[0], q, dq)

    def report_start_torque(self):
        """So experiment_start can warn before the start that this one would refuse."""
        if self.t0 is None:
            st = self.current_start_torque()
            self.exp.set(start_torque=None if st is None else round(st, 2))

    def on_start(self, t, exp_id):
        if self.t0 is not None:
            self.get_logger().warn(f'start {exp_id}: still playing, ignored')
            return
        self.get_logger().info(f'start {exp_id} at {time.strftime("%H:%M:%S", time.localtime(t))}'
                               f'.{int(t % 1 * 1000):03d} (in {t - time.time():.3f} s)')
        self.pending = (t, exp_id)

    def check_start(self, exp_id):
        """The checks at the start time; logs and announces why not, if not."""
        why = None
        st = self.current_start_torque()
        others = self.stack.other_publishers()
        if self.stack.dm_joints and st is None:
            why = 'no joint_states in the last 0.5 s'
        elif others:
            why = (f'something else also sends to {", ".join(others)} '
                   '(mirror_commands? MIRROR=false turns it off)')
        elif st is not None and self.max_start_torque > 0 and st > self.max_start_torque:
            why = (f'the first row would ask {st:.1f} N*m of a joint (max_start_torque '
                   f'{self.max_start_torque}); start the file closer to this pose, or ramp kp in from 0')
        if why:
            self.get_logger().error(f'start {exp_id}: not starting: {why}')
            self.exp.set(state='refused', experiment=exp_id, reason=why)
        return why is None

    def send(self, k):
        self.stack.publish(self.q[k], self.dq[k], self.kp[k], self.kd[k], self.tau[k], self.v[k])

    def worker(self):
        """One loop at `rate`: plays from t0, or holds the last row after the end, or sends nothing.

        A start replaces a hold only at its start time (and only if it passes the checks), so a
        held pose never drops to damping while the next start is on its way.
        """
        log = self.get_logger()
        period = 1.0 / self.rate
        last = len(self.seq.t) - 1
        hold = None
        tick = time.time()
        while not self.stop.is_set():
            tick += period
            pending = self.pending
            wake = min(tick, pending[0]) if pending else tick
            if not sleep_until(wake, self.stop):
                return
            now = time.time()
            if now - tick > 0.1:                   # fell behind (machine busy): don't burst
                tick = now
            if pending and now >= pending[0]:
                self.pending = None
                t0, exp_id = pending
                if self.check_start(exp_id):
                    self.t0, hold, tick = t0, None, t0
                    self.exp.set(state='running', experiment=exp_id, started=t0, reason='')
                    log.info(f'playing {exp_id} ({1000 * (now - t0):.1f} ms after the start time)')
            if self.t0 is not None:
                k = self.seq.index_at(now - self.t0)
                if k == last:
                    self.t0 = None
                    if self.on_end == 'hold':
                        hold = last
                        self.exp.set(state='holding')
                        log.info(f'end of the sequence ({self.seq.duration:.2f} s): holding the last row')
                    else:
                        self.exp.set(state='done')
                        log.info(f'end of the sequence ({self.seq.duration:.2f} s): stopped sending')
                        continue
                self.send(k)
            elif hold is not None:
                self.send(hold)


def main():
    rclpy.init()
    node = None
    try:
        node = Player()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (RuntimeError, ValueError, OSError) as e:
        if node is None:
            print(f'command_player: {e}', flush=True)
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
