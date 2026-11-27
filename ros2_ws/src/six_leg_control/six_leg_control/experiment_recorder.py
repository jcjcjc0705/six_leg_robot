"""Record every experiment on this machine, one rosbag per /experiment/start (docs/ARCHITECTURE.md 5.7, 6.4).

    ros2 run six_leg_control experiment_recorder --ros-args -p namespaces:="['/', '/sim']"
    (ros2 run six_leg_control experiment record, on every machine taking part)

For each start it records from the moment the start arrives (about a second before the start
time) until every source of that experiment has finished (holding, done, stopped or refused) plus
`tail` s, or `max_duration` s after the start time. Into <out_dir>/<experiment id>_<label>/ go the
bag and experiment.json: the start (id, time), this host, the sources' last announcements (files
with sha256, states) and, with `isaac`, what the simulation's model nodes announced on /isaac/models
(each motor model package with the sha256 of its model.onnx, the wheel and IMU models).

A `ros2 bag record` started at the start would miss the first seconds: a new process takes a few
seconds to discover every topic. So one is always waiting, started paused (--start-paused) into a
hidden directory, with its topics already found; a start resumes it (its resume service), the end
of the experiment stops it, the directory gets the experiment's name, and the next one is started.

Only this machine's stacks are recorded (`namespaces`), so a recording never pulls the other
machine's 200 Hz topics over the network:
  - per namespace: joint_states, dynamic_joint_states, the MIT and wheel commands, imu, tf;
  - with `isaac` (a stack here drives Isaac): Isaac's joint command and gains, the step gate's
    state and command, its IMU (100 Hz, simulation time), odometry;
  - always: /experiment/*, /cmd_vel.
Each machine records with its own clock; experiment_compare lines recordings up on the start time.
`label` names the recording: this host by default; <host>-robot and <host>-sim when one machine runs
both stacks on their own ROS domains (one recorder per domain, experiment record).
"""
import json
import os
import re
import shutil
import signal
import socket
import subprocess
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosbag2_interfaces.srv import Resume
from std_msgs.msg import String

from .experiment import QOS, READY_QOS, READY_TOPIC, START_TOPIC

FINISHED = {'holding', 'done', 'stopped', 'refused'}
STACK_TOPICS = (r'joint_states|dynamic_joint_states|mit_controller_[a-z_]+/commands|wheel_controller/commands'
                r'|imu|tf|tf_static')
MODELS_TOPIC = '/isaac/models'     # motor_model_node and imu_model_node, latched
MODELS_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
ISAAC_TOPICS = r'^/isaac/(joint_command|joint_gains|joint_states|step_state|step_command|step_names|step_policy|imu|odom)$'


def rename_bag_files(directory, old, new):
    """The bag's files are named after the directory they were recorded into (<old>_0.mcap)."""
    for name in os.listdir(directory):
        if name.startswith(old):
            os.rename(os.path.join(directory, name), os.path.join(directory, new + name[len(old):]))
    meta = os.path.join(directory, 'metadata.yaml')
    if os.path.exists(meta):
        with open(meta) as f:
            text = f.read()
        with open(meta, 'w') as f:
            f.write(text.replace(old, new))


def topic_regex(namespaces, isaac):
    parts = [r'^/experiment/.*$', r'^/cmd_vel$']
    for ns in namespaces:
        ns = ns.rstrip('/')
        parts.append(f'^{re.escape(ns)}/({STACK_TOPICS})$')
    if isaac:
        parts.append(ISAAC_TOPICS)
    return '|'.join(parts)


class Recorder(Node):
    def __init__(self):
        super().__init__('experiment_recorder')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.out_dir = p('out_dir', '/experiments/recordings')
        self.namespaces = list(p('namespaces', ['/']))
        self.isaac = bool(p('isaac', False))
        self.tail = float(p('tail', 1.0))
        self.max_duration = float(p('max_duration', 600.0))
        self.regex = topic_regex(self.namespaces, self.isaac)
        self.host = socket.gethostname()
        # no '_' in the label: experiment compare splits <id>_<label> at the last one
        self.label = re.sub(r'[^A-Za-z0-9.-]', '-', p('label', '') or self.host)
        self.bag_node = 'experiment_bag_' + re.sub(r'[^A-Za-z0-9_]', '_', self.label)   # one per recorder
        self.resume = self.create_client(Resume, f'/{self.bag_node}/resume')
        self.proc = None             # the paused (or recording) ros2 bag record
        self.armed_dir = None
        self.current = None          # {'id', 't', 'dir', 'finished_at'}
        self.sources = {}            # node -> newest announcement
        self.create_subscription(String, START_TOPIC, self.on_start, QOS)
        self.create_subscription(String, READY_TOPIC, self.on_ready, READY_QOS)
        self.models = {}             # (model, node) -> newest announcement of a simulation model node
        if self.isaac:
            self.create_subscription(String, MODELS_TOPIC, self.on_models, MODELS_QOS)
        self.create_timer(0.2, self.check)
        os.makedirs(self.out_dir, exist_ok=True)
        self.arm()
        self.get_logger().info(f'recording each experiment into {self.out_dir}: topics {self.regex}')

    def arm(self):
        """Start the next ros2 bag record, paused, so it has found its topics before the start."""
        self.armed_dir = os.path.join(self.out_dir, f'.armed_{self.label}_{time.time():.0f}')
        cmd = ['ros2', 'bag', 'record', '-o', self.armed_dir, '-s', 'mcap', '--regex', self.regex,
               '--polling-interval', '50', '--start-paused', '--node-name', self.bag_node]
        self.proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT,
                                     start_new_session=True)

    def end_bag(self):
        proc, self.proc = self.proc, None
        if proc and proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)

    def on_ready(self, msg):
        try:
            info = json.loads(msg.data)
            self.sources[(str(info.get('host', '?')), info['node'])] = info
        except (ValueError, KeyError, TypeError):
            pass

    def on_models(self, msg):
        try:
            info = json.loads(msg.data)
            self.models[(str(info.get('model', '?')), str(info.get('node', '?')))] = info
        except (ValueError, TypeError, AttributeError):
            pass

    def on_start(self, msg):
        try:
            start = json.loads(msg.data)
            exp_id, t = str(start['id']), float(start['t'])
        except (ValueError, KeyError, TypeError):
            return
        if self.current and self.current['id'] == exp_id:
            return                   # experiment_start sends each start a few times
        self.stop('a new experiment started')
        if self.proc is None or self.proc.poll() is not None:
            self.get_logger().warn('the waiting recorder had exited: starting one now, the first seconds may be missing')
            self.arm()
        if not self.resume.service_is_ready():
            self.get_logger().warn(f'/{self.bag_node}/resume not ready yet: the start may be missing')
        self.resume.call_async(Resume.Request())
        directory = os.path.join(self.out_dir, f'{exp_id}_{self.label}')
        self.current = {'id': exp_id, 't': t, 'dir': directory, 'bag': self.armed_dir, 'finished_at': None}
        self.armed_dir = None
        self.get_logger().info(f'experiment {exp_id}: recording into {directory}')

    def mine(self):
        return [s for s in self.sources.values() if s.get('experiment') == self.current['id']]

    def check(self):
        cur = self.current
        if cur is None:
            return
        now = time.time()
        if now > cur['t'] + self.max_duration:
            return self.stop(f'max_duration {self.max_duration:g} s')
        sources = self.mine()
        if now < cur['t'] + 0.5 or not sources:
            return
        if all(s.get('state') in FINISHED for s in sources):
            cur['finished_at'] = cur['finished_at'] or now
            if now - cur['finished_at'] >= self.tail:
                self.stop('every source finished')
        else:
            cur['finished_at'] = None

    def stop(self, why, rearm=True):
        cur = self.current
        if cur is None:
            return
        self.current = None
        self.end_bag()
        if os.path.isdir(cur['bag']):
            os.rename(cur['bag'], cur['dir'])
            rename_bag_files(cur['dir'], os.path.basename(cur['bag']), os.path.basename(cur['dir']))
        info = {'id': cur['id'], 'start_time': cur['t'], 'host': self.host, 'label': self.label,
                'namespaces': self.namespaces, 'domain': os.environ.get('ROS_DOMAIN_ID', '0'),
                'isaac': self.isaac, 'topics': self.regex, 'stopped': why,
                'sources': [self.sources[n] for n in sorted(self.sources)
                            if self.sources[n].get('experiment') == cur['id']]}
        if self.isaac:
            info['models'] = [self.models[k] for k in sorted(self.models)]
            if not self.models:
                self.get_logger().warn(f'experiment {cur["id"]}: no model node announced itself on {MODELS_TOPIC}')
        if os.path.isdir(cur['dir']):
            with open(os.path.join(cur['dir'], 'experiment.json'), 'w') as f:
                json.dump(info, f, indent=1)
        self.get_logger().info(f'experiment {cur["id"]}: stopped recording ({why})')
        if rearm:
            self.arm()

    def close(self):
        self.stop('the recorder was stopped', rearm=False)
        self.end_bag()                     # the waiting one recorded nothing
        if self.armed_dir and os.path.isdir(self.armed_dir):
            shutil.rmtree(self.armed_dir, ignore_errors=True)


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
