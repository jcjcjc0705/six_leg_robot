"""Experiments, from the dev container (docs/ARCHITECTURE.md 5.7): a command source next to each robot
stack on this machine, every source started at once, each experiment recorded, robot and Isaac
copy compared.

    ros2 run six_leg_control experiment play <file.csv> [--only robot|sim] [ROS arguments...]
    ros2 run six_leg_control experiment policy <file.onnx> [--only robot|sim] [--realtime] [ROS arguments...]
    ros2 run six_leg_control experiment start [delay, s]   start every source at once (default 1 s)
    ros2 run six_leg_control experiment status             list the sources
    ros2 run six_leg_control experiment stop               stop this machine's sources
    ros2 run six_leg_control experiment record             record every experiment here (Ctrl-C stops)
    ros2 run six_leg_control experiment pair               connect the robot's and the simulation's ROS domains
    ros2 run six_leg_control experiment compare [<recording> ...] [--window FROM TO]

Run it in the dev container (docker/scripts/dev.sh, after building with r). Each robot stack
announces itself on /six_leg/stacks (six_leg_bringup's stack_info): its machine, namespace,
hardware and whether it mirrors. This looks on both ROS domains (ROBOT_DOMAIN_ID and SIM_DOMAIN_ID
of docker/robot.env, which the dev container gets) and uses this machine's stacks only: the robot
or mock (/) and the Isaac copy (/sim). A source runs on its stack's machine, so the commands never
cross the network; for the other machine's stack, run the same there.

play and policy start one source per stack, each on its stack's domain, then wait for start. The
robot's policy runs on its joint_states; the Isaac copy's on the step gate's physics steps with its
IMU (scene_gate.usda), or with --realtime for the real-time scene.usda on the wall clock and
/isaac/odom. Files are paths, or names under /experiments (the repo's experiments/). ROS arguments
go to the nodes, e.g. -p on_end:=stop. Ctrl-C, or `experiment stop` from another shell, stops them.

start runs experiment_start on the robot's domain (the simulation's if only it runs here); with
both domains here apart, `experiment pair` must run meanwhile so the start reaches both. record
keeps one recording per experiment in /experiments/recordings/<id>_<host>/ (<host>-robot and
<host>-sim when both run here apart); compare lines them up (default: the newest experiment, with
the other machine's recording of it copied next to it). What they write belongs to the owner of
/experiments, not to the container's root.
"""
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time

PKG = 'six_leg_control'
STACKS_TOPIC = '/six_leg/stacks'
SOURCES = ('command_player', 'policy_runner')
EXPERIMENTS = os.environ.get('SIX_LEG_EXPERIMENTS', '/experiments')
RECORDINGS = os.path.join(EXPERIMENTS, 'recordings')
COMMANDS = ('play', 'policy', 'start', 'status', 'stop', 'record', 'pair', 'compare')


class Refused(Exception):
    """Why a command doesn't run; printed, exit status 1."""


def domains():
    """(the robot's ROS domain, the simulation's), as docker/robot.env sets them."""
    return int(os.environ.get('ROBOT_DOMAIN_ID') or 1), int(os.environ.get('SIM_DOMAIN_ID') or 2)


def lib(exe):
    from ament_index_python.packages import get_package_prefix
    return os.path.join(get_package_prefix(PKG), 'lib', PKG, exe)


# ---------------------------------------------------------------- finding the stacks
def probe(domain, wait):
    """The stack announcements and the (namespace, node name) pairs seen on one ROS domain."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=domain)
    try:
        node = rclpy.create_node(f'experiment_probe_{os.getpid()}_{domain}', context=ctx,
                                 start_parameter_services=False)
        found = {}

        def on_stack(msg):
            try:
                info = json.loads(msg.data)
                found[(info['host'], info['namespace'])] = info
            except (ValueError, KeyError, TypeError):
                pass
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, STACKS_TOPIC, on_stack, qos)
        executor = SingleThreadedExecutor(context=ctx)
        executor.add_node(node)
        end = time.monotonic() + wait
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.1)
        nodes = {(ns, name) for name, ns in node.get_node_names_and_namespaces()}
        executor.shutdown()
        node.destroy_node()
    finally:
        rclpy.try_shutdown(context=ctx)
    return list(found.values()), nodes


def local_stacks(seen, host):
    """seen: {domain: (announcements, nodes)} -> this host's stacks, robot first, and the
    (domain, namespace) pairs that already have a command source."""
    stacks, busy = [], set()
    for domain, (infos, nodes) in seen.items():
        for info in infos:
            if info.get('host') != host:
                continue
            ns = info.get('namespace') or '/'
            stacks.append({'side': 'robot' if ns == '/' else 'sim', 'namespace': ns, 'domain': domain,
                           'hardware': info.get('hardware', ''), 'mirror': bool(info.get('mirror'))})
        busy |= {(domain, ns) for ns, name in nodes if name in SOURCES}
    stacks.sort(key=lambda s: (s['side'] != 'robot', s['domain']))
    return stacks, busy


def survey(wait=2.0):
    seen, errors = {}, []

    def run(domain):
        try:
            seen[domain] = probe(domain, wait)
        except Exception as e:      # noqa: BLE001: reported below
            errors.append(f'ROS domain {domain}: {e}')
    threads = [threading.Thread(target=run, args=(d,)) for d in sorted(set(domains()))]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    if errors:
        raise Refused('\n'.join(errors))
    return local_stacks(seen, socket.gethostname())


def no_stack(what=''):
    robot, sim = domains()
    return Refused(f'No robot stack{what} of this machine on ROS domain {robot} or {sim} (ROBOT_DOMAIN_ID, '
                   'SIM_DOMAIN_ID): start one first (docker/scripts/robot.sh, mock.sh, isaac.sh, sim.sh or '
                   'both.sh), give it a few seconds, and rebuild the robot image if it is older than '
                   "six_leg_bringup's stack_info (robot.sh build).")


# ---------------------------------------------------------------- what to run
def plan_sources(stacks, busy, only=''):
    """The stacks to start a source for, or Refused."""
    if only:
        stacks = [s for s in stacks if s['side'] == only]
    if not stacks:
        raise no_stack(f' ({only})' if only else '')
    for s in stacks:
        if s['side'] == 'sim' and s['mirror']:
            raise Refused("The Isaac copy mirrors the robot's commands (MIRROR=true, both.sh's default), so it "
                          'would get two command streams. Restart it with MIRROR=false, or use --only robot.')
        if (s['domain'], s['namespace']) in busy:
            raise Refused(f"A command source already runs for {s['side']} ({s['namespace']}): "
                          'ros2 run six_leg_control experiment stop first.')
    return stacks


def source_command(exe_path, exe, stack, file, realtime=False, ros_args=()):
    args = [exe_path, '--ros-args', '-r', f"__ns:={stack['namespace']}", '-p', f'file:={file}']
    if exe == 'policy_runner' and (stack['side'] == 'sim' or stack['hardware'] == 'isaac'):
        args += ['-p', 'imu_source:=odom', '-p', 'clock:=wall'] if realtime else ['-p', 'clock:=steps']
    return args + list(ros_args)


def start_domain(stacks, pair_running):
    """The ROS domain to start (and list) the sources on."""
    if len({s['domain'] for s in stacks}) > 1 and not pair_running:
        raise Refused('The robot and the simulation run here on two ROS domains: run '
                      '`ros2 run six_leg_control experiment pair` in another shell first, so the start '
                      'reaches both.')
    robot = [s for s in stacks if s['side'] == 'robot']
    return (robot or stacks)[0]['domain'] if stacks else domains()[0]


def record_plan(stacks, host):
    """[(domain, ROS arguments)] for one experiment_recorder per domain of this machine's stacks."""
    by_domain = {}
    for s in stacks:
        by_domain.setdefault(s['domain'], []).append(s)
    plan = []
    for domain, group in sorted(by_domain.items()):
        namespaces = '[' + ', '.join(repr(s['namespace']) for s in group) + ']'
        isaac = any(s['side'] == 'sim' or s['hardware'] == 'isaac' for s in group)
        args = ['--ros-args', '-p', f'namespaces:={namespaces}', '-p', f'isaac:={str(isaac).lower()}']
        if len(by_domain) > 1:
            args += ['-p', f"label:={host}-{'-'.join(s['side'] for s in group)}"]
        plan.append((domain, args))
    return plan


def recordings_to_compare(names, root=RECORDINGS):
    """The recording directories to compare: the ones named, or the newest experiment's."""
    if not names:
        done = []           # (time, directory) of every finished recording (hidden ones are waiting)
        for n in os.listdir(root) if os.path.isdir(root) else []:
            info = os.path.join(root, n, 'experiment.json')
            if not n.startswith('.') and os.path.isfile(info):
                done.append((os.path.getmtime(info), n))
        if not done:
            raise Refused(f'No recordings in {root} (ros2 run six_leg_control experiment record).')
        exp_id = max(done)[1].rsplit('_', 1)[0]       # <experiment id>_<label>
        return sorted(os.path.join(root, n) for _, n in done if n.startswith(exp_id + '_'))
    out = []
    for name in names:
        path = os.path.abspath(name if os.path.isdir(name) else os.path.join(root, name))
        if not os.path.isfile(os.path.join(path, 'experiment.json')):
            raise Refused(f'{name}: not a recording (no experiment.json)')
        out.append(path)
    return out


def experiment_file(name):
    for path in (name, os.path.join(EXPERIMENTS, name)):
        if os.path.isfile(path):
            return os.path.abspath(path)
    raise Refused(f'{name}: no such file, here or under {EXPERIMENTS}')


def parse_source_args(argv):
    """[file, --only robot|sim, --realtime, ROS arguments...] -> (file, only, realtime, ros_args)."""
    if not argv:
        raise Refused('Which file? e.g. ros2 run six_leg_control experiment policy walk.onnx')
    file, only, realtime, ros_args = argv[0], '', False, []
    rest = list(argv[1:])
    while rest:
        tok = rest.pop(0)
        if tok == '--only':
            only = rest.pop(0) if rest else ''
            if only not in ('robot', 'sim'):
                raise Refused('--only takes robot or sim')
        elif tok == '--realtime':
            realtime = True
        elif tok != '--ros-args':
            ros_args.append(tok)
    return file, only, realtime, ros_args


# ---------------------------------------------------------------- running
def pgrep(pattern):
    out = subprocess.run(['pgrep', '-f', '--', pattern], capture_output=True, text=True).stdout
    return [int(p) for p in out.split()]


def give_back(root=RECORDINGS):
    """Make what this run wrote under root belong to the owner of /experiments (the user on the host)."""
    try:
        st = os.stat(EXPERIMENTS)
    except OSError:
        return
    if os.geteuid() != 0 or st.st_uid == 0 or not os.path.isdir(root):
        return
    for dirpath, _, files in os.walk(root):
        for path in [dirpath] + [os.path.join(dirpath, f) for f in files]:
            try:
                if os.lstat(path).st_uid == 0:
                    os.lchown(path, st.st_uid, st.st_gid)
            except OSError:
                pass


class Children:
    """Programs running side by side, each on its ROS domain, their output prefixed with a label.
    Each has its own process group: Ctrl-C reaches this process only, which passes one SIGINT on,
    so every program gets to shut down properly (a source's controllers go to damping)."""

    def __init__(self):
        self.procs = []

    def start(self, label, cmd, domain):
        env = dict(os.environ, ROS_DOMAIN_ID=str(domain))
        p = subprocess.Popen(cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                             bufsize=1, start_new_session=True)
        t = threading.Thread(target=self._copy, args=(label, p), daemon=True)
        t.start()
        self.procs.append((p, t))

    @staticmethod
    def _copy(label, p):
        for line in p.stdout:
            print(f'[{label}] {line}', end='', flush=True)

    def alive(self):
        return [p for p, _ in self.procs if p.poll() is None]

    def wait(self):
        try:
            while self.alive():
                time.sleep(0.2)
        except KeyboardInterrupt:
            self.interrupt()
        for _, t in self.procs:
            t.join(timeout=1.0)
        return max([p.returncode or 0 for p, _ in self.procs] + [0])

    def interrupt(self):
        print('Stopping ...', flush=True)
        for p in self.alive():
            os.killpg(p.pid, signal.SIGINT)
        end = time.monotonic() + 10.0
        while self.alive() and time.monotonic() < end:
            time.sleep(0.1)
        for p in self.alive():
            os.killpg(p.pid, signal.SIGTERM)


def run_foreground(cmd, domain=None):
    """One program in this terminal (it gets Ctrl-C itself); its exit status."""
    env = dict(os.environ) if domain is None else dict(os.environ, ROS_DOMAIN_ID=str(domain))
    p = subprocess.Popen(cmd, env=env)
    while True:
        try:
            return p.wait()
        except KeyboardInterrupt:
            continue


# ---------------------------------------------------------------- commands
def cmd_sources(exe, argv):
    file, only, realtime, ros_args = parse_source_args(argv)
    path = experiment_file(file)
    stacks, busy = survey()
    stacks = plan_sources(stacks, busy, only)
    children = Children()
    for s in stacks:
        print(f"{s['side']} ({s['namespace']}, ROS domain {s['domain']}, {s['hardware']}): {exe} {path}", flush=True)
        children.start(s['side'], source_command(lib(exe), exe, s, path, realtime, ros_args), s['domain'])
    return children.wait()


def cmd_start(argv, status=False):
    stacks, _ = survey()
    domain = start_domain(stacks, bool(pgrep(lib('pair_bridge'))))
    args = ['--status'] if status else ['--delay', argv[0] if argv else '1']
    return run_foreground([lib('experiment_start')] + args, domain)


def cmd_stop():
    pattern = os.path.dirname(lib('policy_runner')) + '/(' + '|'.join(SOURCES) + ')'
    if not pgrep(pattern):
        print('No command source runs here.')
        return 0
    print('Stopping the command sources (the controllers go to damping 0.5 s after the last command)...')
    subprocess.run(['pkill', '-INT', '-f', '--', pattern])
    end = time.monotonic() + 5.0
    while pgrep(pattern) and time.monotonic() < end:
        time.sleep(0.1)
    return 0


def cmd_pair():
    robot, sim = domains()
    if robot == sim:
        raise Refused(f'The robot and the simulation are both on ROS domain {robot} (docker/robot.env): they '
                      'already see each other, nothing to connect.')
    if pgrep(lib('pair_bridge')):
        raise Refused('experiment pair already runs on this machine.')
    return run_foreground([lib('pair_bridge'), '--ros-args', '-p', f'robot_domain:={robot}',
                           '-p', f'sim_domain:={sim}'])


def cmd_record():
    stacks, _ = survey()
    if not stacks:
        raise no_stack()
    os.makedirs(RECORDINGS, exist_ok=True)
    print('Recording every experiment of this machine\'s stacks (' +
          ', '.join(f"{s['namespace']} on ROS domain {s['domain']}" for s in stacks) +
          f') into {RECORDINGS}. Ctrl-C stops.', flush=True)
    children = Children()
    host = socket.gethostname()
    plan = record_plan(stacks, host)
    for domain, args in plan:
        label = next((a.split(':=', 1)[1] for a in args if a.startswith('label:=')), host)
        children.start(label, [lib('experiment_recorder')] + args, domain)
    try:
        return children.wait()
    finally:
        give_back()


def cmd_compare(argv):
    names, options = [], []
    rest = list(argv)
    while rest:
        tok = rest.pop(0)
        if tok == '--window':
            options += [tok] + rest[:2]
            rest = rest[2:]
        else:
            names.append(tok)
    paths = recordings_to_compare(names)
    try:
        return run_foreground([lib('experiment_compare')] + paths + options)
    finally:
        give_back()


def _terminate(signum, frame):
    raise KeyboardInterrupt


def main(argv=None):
    # Ctrl-C and SIGTERM (docker stop) end it the same way, passing one SIGINT to each program it
    # runs. Set explicitly: a shell starts background commands with SIGINT ignored, which Python and
    # every program started from it would otherwise keep.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, _terminate)
    argv = sys.argv[1:] if argv is None else argv
    if not argv or argv[0] not in COMMANDS:
        print(__doc__.split('\n\n')[1])
        return 1
    command, rest = argv[0], argv[1:]
    try:
        if command in ('play', 'policy'):
            return cmd_sources('command_player' if command == 'play' else 'policy_runner', rest)
        if command == 'start':
            return cmd_start(rest)
        if command == 'status':
            return cmd_start(rest, status=True)
        if command == 'stop':
            return cmd_stop()
        if command == 'record':
            return cmd_record()
        if command == 'pair':
            return cmd_pair()
        return cmd_compare(rest)
    except Refused as e:
        print(e, file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
