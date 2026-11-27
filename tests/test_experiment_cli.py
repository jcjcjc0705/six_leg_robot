"""ros2_ws/src/six_leg_control/six_leg_control/experiment_cli.py without ROS: which stacks are this
machine's, what each source and recorder is started with, and which recordings compare picks."""
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ros2_ws', 'src', 'six_leg_control'))
from six_leg_control import experiment_cli as e  # noqa: E402

ROBOT = {'side': 'robot', 'namespace': '/', 'domain': 1, 'hardware': 'real', 'mirror': False}
SIM = {'side': 'sim', 'namespace': '/sim', 'domain': 2, 'hardware': 'isaac', 'mirror': False}


def announce(host, ns, hardware, mirror=False):
    return {'host': host, 'namespace': ns, 'hardware': hardware, 'mirror': mirror}


def test_local_stacks_only_this_host():
    seen = {1: ([announce('aipc', '/', 'real')], {('/', 'policy_runner')}),
            2: ([announce('desk', '/sim', 'isaac'), announce('desk', '/', 'isaac')], set())}
    stacks, busy = e.local_stacks(seen, 'desk')
    assert [(s['side'], s['domain']) for s in stacks] == [('robot', 2), ('sim', 2)]
    assert busy == {(1, '/')}
    stacks, _ = e.local_stacks(seen, 'aipc')
    assert stacks == [dict(ROBOT)]


def test_plan_refuses():
    with pytest.raises(e.Refused, match='No robot stack'):
        e.plan_sources([], set())
    with pytest.raises(e.Refused, match=r'\(sim\)'):
        e.plan_sources([ROBOT], set(), 'sim')
    with pytest.raises(e.Refused, match='mirrors'):
        e.plan_sources([ROBOT, dict(SIM, mirror=True)], set())
    assert e.plan_sources([ROBOT, dict(SIM, mirror=True)], set(), 'robot') == [ROBOT]
    with pytest.raises(e.Refused, match='already runs'):
        e.plan_sources([ROBOT, SIM], {(2, '/sim')})


def test_source_commands():
    cmd = e.source_command('/x/policy_runner', 'policy_runner', ROBOT, '/experiments/a.onnx', ros_args=['-p', 'on_end:=stop'])
    assert cmd == ['/x/policy_runner', '--ros-args', '-r', '__ns:=/', '-p', 'file:=/experiments/a.onnx',
                   '-p', 'on_end:=stop']
    assert e.source_command('p', 'policy_runner', SIM, 'f')[-2:] == ['-p', 'clock:=steps']
    assert e.source_command('p', 'policy_runner', SIM, 'f', realtime=True)[-4:] == \
        ['-p', 'imu_source:=odom', '-p', 'clock:=wall']
    isaac_robot = dict(ROBOT, hardware='isaac', domain=2)          # isaac.sh: the robot's namespace on Isaac
    assert e.source_command('p', 'policy_runner', isaac_robot, 'f')[-1] == 'clock:=steps'
    assert 'clock:=steps' not in e.source_command('c', 'command_player', SIM, 'f')


def test_parse_source_args():
    assert e.parse_source_args(['walk.onnx', '--only', 'sim', '--realtime', '--ros-args', '-p', 'a:=1']) == \
        ('walk.onnx', 'sim', True, ['-p', 'a:=1'])
    with pytest.raises(e.Refused):
        e.parse_source_args(['walk.onnx', '--only', 'both'])
    with pytest.raises(e.Refused):
        e.parse_source_args([])


def test_start_domain():
    assert e.start_domain([ROBOT], False) == 1
    assert e.start_domain([SIM], False) == 2
    assert e.start_domain([ROBOT, SIM], True) == 1
    with pytest.raises(e.Refused, match='pair'):
        e.start_domain([ROBOT, SIM], False)
    assert e.start_domain([ROBOT, dict(SIM, domain=1)], False) == 1     # both.sh: one domain


def test_record_plan():
    one = e.record_plan([ROBOT, dict(SIM, domain=1)], 'desk')       # both.sh
    assert one == [(1, ['--ros-args', '-p', "namespaces:=['/', '/sim']", '-p', 'isaac:=true'])]
    two = e.record_plan([ROBOT, SIM], 'desk')                       # robot.sh and sim.sh apart
    assert [d for d, _ in two] == [1, 2]
    assert two[0][1][-2:] == ['-p', 'label:=desk-robot'] and 'isaac:=false' in two[0][1]
    assert two[1][1][-2:] == ['-p', 'label:=desk-sim']


def test_recordings_to_compare(tmp_path):
    root = tmp_path / 'recordings'
    for name, t in (('20261127-1000_desk', 1), ('20261127-1100_desk-robot', 2), ('20261127-1100_aipc', 3),
                    ('.waiting', 4)):
        (root / name).mkdir(parents=True)
        (root / name / 'experiment.json').write_text(json.dumps({}))
        os.utime(root / name / 'experiment.json', (t, t))
    picked = e.recordings_to_compare([], str(root))
    assert [os.path.basename(p) for p in picked] == ['20261127-1100_aipc', '20261127-1100_desk-robot']
    assert e.recordings_to_compare(['20261127-1000_desk'], str(root)) == [str(root / '20261127-1000_desk')]
    with pytest.raises(e.Refused):
        e.recordings_to_compare(['nope'], str(root))
    with pytest.raises(e.Refused, match='No recordings'):
        e.recordings_to_compare([], str(tmp_path / 'empty'))
