"""robot_image/six_leg_bringup/launch/six_leg_devices.py: which devices the real stack starts with."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'six_leg_bringup', 'launch'))
import six_leg_devices as d  # noqa: E402

ARM_L = 'base_arm_l,arm_l1_l2,arm_l2_l3,arm_l3_gripper_l,arm_l_gripper'
EVERYTHING = [f'can_{k}' for k in d.LIMBS] + ['imu'] + d.LIDARS + d.TOFS + [d.MEGA]
CAMS = {'camera_front': {'serial_no': '135122250534', 'asic_serial': '119623060280'},
        'camera_back': {'serial_no': '239622301031', 'asic_serial': '308243061875'}}
BOTH_CAMERAS = [('119623060280', 5000, '2-1'), ('308243061875', 5000, '2-2')]
LOAD_CAMERAS = d.load_cameras                   # the real one, before the fixture below replaces it


@pytest.fixture(autouse=True)
def no_cameras(monkeypatch):
    """Not this machine's cameras: none plugged in unless a test says so, the serials above."""
    monkeypatch.setattr(d, 'realsense_usb', lambda sys_root='/sys': [])
    monkeypatch.setattr(d, 'load_cameras', lambda path=None: CAMS)


def plugged(*names):
    paths = {f'/dev/six_leg/{n}' for n in names}
    return lambda p: p in paths


def test_everything_there():
    p = d.resolve('all', 'all', 'auto', exists=plugged(*EVERYTHING), usb=BOTH_CAMERAS)
    assert p.joints == 'all' and p.imu
    assert [n for n, _ in p.lidars] == ['lidar_up', 'lidar_down']
    assert p.cameras == [('camera_front', '135122250534'), ('camera_back', '239622301031')]
    assert [n for n, _ in p.tofs] == d.TOFS
    assert p.mega == '/dev/six_leg/arduino_mega'
    assert sum(' ok' in line for line in p.lines) == 16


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
        d.resolve(ARM_L, 'all', 'auto', exists=plugged('can_arm_l', *d.LIDARS), usb=BOTH_CAMERAS)
    assert 'Missing: imu' in str(e.value)
    with pytest.raises(d.MissingDevices) as e:
        d.resolve('all', 'all', 'false', lidar='false', exists=plugged('can_arm_l', 'imu'))
    assert 'can_lf' in str(e.value) and 'imu' not in str(e.value).split('Missing:')[1]
    with pytest.raises(d.MissingDevices, match='lidar_up'):
        d.resolve(ARM_L, 'all', 'auto', exists=plugged('can_arm_l', 'imu', 'lidar_down'), usb=BOTH_CAMERAS)
    with pytest.raises(d.MissingDevices, match='camera_back'):
        d.resolve(ARM_L, 'all', 'auto', exists=plugged('can_arm_l', 'imu', *d.LIDARS), usb=BOTH_CAMERAS[:1])


def test_cameras():
    # by the USB serial; the driver gets the camera's own serial
    p = d.resolve(ARM_L, 'auto', 'auto', exists=plugged('can_arm_l'), usb=BOTH_CAMERAS[1:])
    assert p.cameras == [('camera_back', '239622301031')]
    assert any('camera_front' in line and 'left out' in line for line in p.lines)
    # cameras alone: no controller_manager, like the LiDARs
    p = d.resolve(ARM_L, 'auto', 'auto', exists=plugged(), usb=BOTH_CAMERAS)
    assert len(p.cameras) == 2 and not p.ros2_control
    # on USB 2: started, with a warning; without a serial: can't tell which, so said apart
    p = d.resolve(ARM_L, 'auto', 'auto', exists=plugged('can_arm_l'),
                  usb=[('119623060280', 480, '1-2'), ('', 480, '1-1')])
    assert p.cameras == [('camera_front', '135122250534')]
    assert any('camera_front' in line and 'USB 2' in line for line in p.lines)
    assert any('no serial' in line and '1-1' in line for line in p.lines)
    # camera:=false, camera:=true, and a camera whose serials aren't known yet
    p = d.resolve(ARM_L, 'auto', 'auto', exists=plugged('can_arm_l'), camera='false', usb=BOTH_CAMERAS)
    assert p.cameras == []
    with pytest.raises(d.MissingDevices, match='camera_back'):
        d.resolve(ARM_L, 'auto', 'auto', exists=plugged('can_arm_l'), camera='true', usb=BOTH_CAMERAS[:1])
    unknown = {'camera_front': CAMS['camera_front'], 'camera_back': {'serial_no': '', 'asic_serial': ''}}
    p = d.resolve(ARM_L, 'auto', 'auto', exists=plugged('can_arm_l'), cameras=unknown, usb=BOTH_CAMERAS)
    assert p.cameras == [('camera_front', '135122250534')]
    assert any('camera_back' in line and 'NOT SET' in line for line in p.lines)
    with pytest.raises(ValueError):
        d.resolve(ARM_L, 'auto', 'auto', camera='maybe', exists=plugged())


def test_tofs():
    p = d.resolve(ARM_L, 'auto', 'auto', exists=plugged('can_arm_l', 'tof_up_left', 'tof_up_right'))
    assert p.tofs == [('tof_up_left', '/dev/six_leg/tof_up_left'), ('tof_up_right', '/dev/six_leg/tof_up_right')]
    assert any('tof_down_right' in line and 'left out' in line for line in p.lines)
    p = d.resolve(ARM_L, 'auto', 'auto', exists=plugged('tof_up_left'))      # ToFs alone
    assert p.tofs and not p.ros2_control
    assert d.resolve(ARM_L, 'auto', 'auto', tof='false', exists=plugged('can_arm_l', *d.TOFS)).tofs == []
    with pytest.raises(d.MissingDevices, match='tof_down_left'):
        d.resolve(ARM_L, 'auto', 'auto', tof='true', exists=plugged('can_arm_l', 'tof_up_left', 'tof_up_right'))


def test_mega():
    p = d.resolve(ARM_L, 'auto', 'auto', exists=plugged('can_arm_l', d.MEGA))
    assert p.mega == '/dev/six_leg/arduino_mega' and p.ros2_control
    p = d.resolve(ARM_L, 'auto', 'auto', exists=plugged(d.MEGA))        # the Mega alone
    assert p.mega and not p.ros2_control
    assert d.resolve(ARM_L, 'auto', 'auto', exists=plugged('can_arm_l')).mega is None
    assert d.resolve(ARM_L, 'auto', 'auto', mega='false', exists=plugged('can_arm_l', d.MEGA)).mega is None
    with pytest.raises(d.MissingDevices, match='arduino_mega'):
        d.resolve(ARM_L, 'auto', 'auto', mega='true', exists=plugged('can_arm_l'))
    assert d.GPS == ['gps_up', 'gps_down'] and len(d.IRS) == 6


def test_the_megas_parameters_name_what_the_devices_table_names():
    """config/mega_hub.yaml (what is wired to the Mega) and six_leg_devices.py's GPS and IRS, which
    state_monitor and the URDF use, name the same topics."""
    yaml = pytest.importorskip('yaml')
    path = os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'six_leg_bringup', 'config', 'mega_hub.yaml')
    with open(path) as f:
        params = yaml.safe_load(f)['/**']['ros__parameters']
    gps = [n for n in params['devices'] if params[n]['plugin'] == 'ublox_max_m10s/hub_gps.py']
    irs = [n for n in params['devices'] if params[n]['plugin'] == 'gp2y0a02_ir/hub_ir.py']
    assert gps == d.GPS and len(irs) == 1 and params[irs[0]]['names'] == d.IRS
    ir = params[irs[0]]
    assert len(ir['analog']) == len(ir['scale']) == len(ir['exponent']) == len(d.IRS)
    assert sorted(params[n]['uart'] for n in gps) == [1, 2]


def test_ir_ui_writes_this_robots_calibration(tmp_path):
    """gp2y0a02_ir's ir_cal.py (what ir_ui.py --config writes with) reads and changes config/mega_hub.yaml."""
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'hardware', 'sensors',
                                    'gp2y0a02_ir', 'tools'))
    import ir_cal
    path = os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'six_leg_bringup', 'config', 'mega_hub.yaml')
    copy = tmp_path / 'mega_hub.yaml'
    copy.write_text(open(path).read())
    scales, exponents = ir_cal.read_config(path)
    assert len(scales) == len(exponents) == len(d.IRS)
    ir_cal.write_config(str(copy), 2, 0.5, 1.2)
    assert ir_cal.read_config(str(copy)) == (scales[:2] + [0.5] + scales[3:], exponents[:2] + [1.2] + exponents[3:])


def test_load_cameras(tmp_path):
    f = tmp_path / 'cameras.yaml'
    f.write_text('# comment\ncamera_front:\n  serial_no: "123"   # note\n  asic_serial: \'456\'\ncamera_back:\n'
                 '  serial_no: ""\n')
    assert LOAD_CAMERAS(str(f)) == {'camera_front': {'serial_no': '123', 'asic_serial': '456'},
                                    'camera_back': {'serial_no': ''}}
    assert set(LOAD_CAMERAS()) == {'camera_front', 'camera_back'}       # the repo's file


def test_switches_and_port_overrides():
    with pytest.raises(d.MissingDevices):
        d.resolve('none', 'auto', 'true', exists=plugged())
    p = d.resolve(ARM_L, 'auto', 'false', lidar='false', exists=plugged('can_arm_l', 'imu', *d.LIDARS))
    assert p.joints == ARM_L and not p.imu and p.lidars == []
    with pytest.raises(d.MissingDevices, match='lidar_down'):
        d.resolve(ARM_L, 'auto', 'auto', lidar='true', exists=plugged('can_arm_l', 'lidar_up'))
    p = d.resolve('leg_lf1_lf2,leg_lf_wheel', 'all', 'false', ports={'lf': '/dev/ttyACM0'}, lidar='false',
                  camera='false', tof='false', mega='false', exists=lambda q: q == '/dev/ttyACM0')
    assert p.joints == 'leg_lf1_lf2,leg_lf_wheel'
    p = d.resolve(ARM_L, 'auto', 'auto', lidar_ports={'lidar_up': '/dev/ttyUSB7'},
                  exists=lambda q: q in ('/dev/six_leg/can_arm_l', '/dev/ttyUSB7'))
    assert p.lidars == [('lidar_up', '/dev/ttyUSB7')]
    with pytest.raises(ValueError):
        d.resolve('all', 'some', 'auto', exists=plugged())
    with pytest.raises(ValueError):
        d.resolve('all', 'auto', 'auto', lidar='maybe', exists=plugged())
