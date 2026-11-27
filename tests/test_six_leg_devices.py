"""robot_image/six_leg_bringup/launch/six_leg_devices.py: which devices the real stack starts with."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'six_leg_bringup', 'launch'))
import six_leg_devices as d  # noqa: E402

ARM_L = 'base_arm_l,arm_l1_l2,arm_l2_l3,arm_l3_gripper_l,arm_l_gripper'
EVERYTHING = [f'can_{k}' for k in d.LIMBS] + ['imu'] + d.LIDARS


def plugged(*names):
    paths = {f'/dev/six_leg/{n}' for n in names}
    return lambda p: p in paths


def test_everything_there():
    p = d.resolve('all', 'all', 'auto', exists=plugged(*EVERYTHING))
    assert p.joints == 'all' and p.imu
    assert [n for n, _ in p.lidars] == ['lidar_up', 'lidar_down']
    assert sum(' ok' in line for line in p.lines) == 9


def test_auto_leaves_out_missing_devices():
    p = d.resolve('all', 'auto', 'auto', exists=plugged('can_arm_l', 'lidar_down'))
    assert p.joints == ARM_L and not p.imu and [n for n, _ in p.lidars] == ['lidar_down']
    assert any('can_lf' in line and 'MISSING' in line for line in p.lines)
    assert any('lidar_up' in line and 'left out' in line for line in p.lines)


def test_auto_bench():
    p = d.resolve(ARM_L, 'auto', 'auto', exists=plugged('can_arm_l', 'imu'))
    assert p.joints == ARM_L and p.imu and p.lidars == []
    p = d.resolve(ARM_L, 'auto', 'auto', exists=plugged('imu'))
    assert p.joints == 'none' and p.imu
    assert any('can_lf' in line and 'off' in line for line in p.lines)   # not asked for, not missing


def test_nothing_to_start():
    with pytest.raises(d.MissingDevices) as e:
        d.resolve(ARM_L, 'auto', 'auto', exists=plugged())
    assert 'Nothing to start' in str(e.value)
    with pytest.raises(d.MissingDevices):
        d.resolve('none', 'auto', 'false', exists=plugged('imu'))
    with pytest.raises(d.MissingDevices):
        d.resolve(ARM_L, 'auto', 'auto', lidar='false', exists=plugged(*d.LIDARS))


def test_lidars_alone_run_without_controller_manager():
    p = d.resolve(ARM_L, 'auto', 'auto', exists=plugged(*d.LIDARS))
    assert p.joints == 'none' and not p.imu and len(p.lidars) == 2 and not p.ros2_control
    assert d.resolve(ARM_L, 'auto', 'auto', exists=plugged('imu', *d.LIDARS)).ros2_control
    assert d.resolve(ARM_L, 'auto', 'auto', exists=plugged('can_arm_l')).ros2_control


def test_all_refuses_and_names_what_is_missing():
    with pytest.raises(d.MissingDevices) as e:
        d.resolve(ARM_L, 'all', 'auto', exists=plugged('can_arm_l', *d.LIDARS))
    assert 'Missing: imu' in str(e.value)
    with pytest.raises(d.MissingDevices) as e:
        d.resolve('all', 'all', 'false', lidar='false', exists=plugged('can_arm_l', 'imu'))
    assert 'can_lf' in str(e.value) and 'imu' not in str(e.value).split('Missing:')[1]
    with pytest.raises(d.MissingDevices, match='lidar_up'):
        d.resolve(ARM_L, 'all', 'auto', exists=plugged('can_arm_l', 'imu', 'lidar_down'))


def test_switches_and_port_overrides():
    with pytest.raises(d.MissingDevices):
        d.resolve('none', 'auto', 'true', exists=plugged())
    p = d.resolve(ARM_L, 'auto', 'false', lidar='false', exists=plugged('can_arm_l', 'imu', *d.LIDARS))
    assert p.joints == ARM_L and not p.imu and p.lidars == []
    with pytest.raises(d.MissingDevices, match='lidar_down'):
        d.resolve(ARM_L, 'auto', 'auto', lidar='true', exists=plugged('can_arm_l', 'lidar_up'))
    p = d.resolve('leg_lf1_lf2,leg_lf_wheel', 'all', 'false', ports={'lf': '/dev/ttyACM0'}, lidar='false',
                  exists=lambda q: q == '/dev/ttyACM0')
    assert p.joints == 'leg_lf1_lf2,leg_lf_wheel'
    p = d.resolve(ARM_L, 'auto', 'auto', lidar_ports={'lidar_up': '/dev/ttyUSB7'},
                  exists=lambda q: q in ('/dev/six_leg/can_arm_l', '/dev/ttyUSB7'))
    assert p.lidars == [('lidar_up', '/dev/ttyUSB7')]
    with pytest.raises(ValueError):
        d.resolve('all', 'some', 'auto', exists=plugged())
    with pytest.raises(ValueError):
        d.resolve('all', 'auto', 'auto', lidar='maybe', exists=plugged())
