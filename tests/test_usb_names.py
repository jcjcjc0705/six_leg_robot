"""robot_image/hardware/udev/usb_names.py on a fake sysfs: how devices are found, told apart and written as rules."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'hardware', 'udev'))
import usb_names as u  # noqa: E402


def fake_device(root, tty, port, vid, pid, serial=None, product='Chip'):
    usb = os.path.join(root, 'devices', 'usb1', port.split('.')[0], port)
    os.makedirs(os.path.join(usb, f'{port}:1.0', tty))
    for name, value in (('idVendor', vid), ('idProduct', pid), ('serial', serial), ('product', product)):
        if value is not None:
            with open(os.path.join(usb, name), 'w') as f:
                f.write(value + '\n')
    cls = os.path.join(root, 'class', 'tty', tty)
    os.makedirs(cls)
    os.symlink(os.path.join(usb, f'{port}:1.0', tty), os.path.join(cls, 'device'))


@pytest.fixture
def sysfs(tmp_path):
    root = str(tmp_path)
    fake_device(root, 'ttyUSB0', '1-4.4', '10c4', 'ea60', '0001', 'CP2102')     # the IMU
    fake_device(root, 'ttyUSB1', '1-4.3', '10c4', 'ea60', '0001', 'CP2102')     # a twin
    fake_device(root, 'ttyACM0', '1-4.2', '2e88', '4603', '00000000050C', 'CDC Device')
    fake_device(root, 'ttyUSB2', '1-3', '1a86', '7523', None, 'CH340')          # no serial
    os.makedirs(os.path.join(root, 'class', 'tty', 'tty0'))                     # not USB
    return root


def test_devices(sysfs):
    found = {d['tty']: d for d in u.devices(sysfs)}
    assert sorted(found) == ['ttyACM0', 'ttyUSB0', 'ttyUSB1', 'ttyUSB2']
    assert found['ttyUSB0']['port'] == '1-4.4'
    assert (found['ttyACM0']['vid'], found['ttyACM0']['serial']) == ('2e88', '00000000050C')
    assert found['ttyUSB2']['serial'] is None


def test_choose(sysfs):
    plugged = u.devices(sysfs)
    by = {d['tty']: d for d in plugged}
    assert u.choose(by['ttyACM0'], plugged)[0] == 'serial'
    assert u.choose(by['ttyUSB0'], plugged)[0] == 'port'          # shares 0001 with ttyUSB1
    assert u.choose(by['ttyUSB2'], plugged)[0] == 'port'          # no serial
    assert u.choose(by['ttyUSB0'], [by['ttyUSB0']])[0] == 'serial'
    with pytest.raises(u.UserError):
        u.choose(by['ttyUSB0'], plugged, 'serial')
    with pytest.raises(u.UserError):
        u.choose(by['ttyUSB2'], plugged, 'serial')


def test_rules_and_matching(sysfs):
    plugged = u.devices(sysfs)
    by = {d['tty']: d for d in plugged}
    serial = {'by': 'serial', 'vid': '2e88', 'pid': '4603', 'serial': '00000000050C', 'port': None}
    port = {'by': 'port', 'vid': '10c4', 'pid': 'ea60', 'serial': None, 'port': '1-4.4'}
    assert u.rule('can', serial) == ('SUBSYSTEM=="tty", ATTRS{idVendor}=="2e88", ATTRS{idProduct}=="4603", '
                                     'ATTRS{serial}=="00000000050C", SYMLINK+="usb_names/can"')
    assert u.rule('imu', port) == ('SUBSYSTEM=="tty", KERNELS=="1-4.4", ATTRS{idVendor}=="10c4", '
                                   'ATTRS{idProduct}=="ea60", SYMLINK+="usb_names/imu"')
    assert [d['tty'] for d in plugged if u.matches(port, d)] == ['ttyUSB0']
    twins = {'by': 'serial', 'vid': '10c4', 'pid': 'ea60', 'serial': '0001', 'port': None}
    assert sorted(d['tty'] for d in plugged if u.matches(twins, d)) == ['ttyUSB0', 'ttyUSB1']
    text = u.rules_text({'imu': dict(port, product='CP2102')}, 'records/x.json')
    assert text.count('SYMLINK+=') == 1 and 'by USB port 1-4.4' in text


def test_records_round_trip(tmp_path):
    path = str(tmp_path / 'host.json')
    names = {'imu': {'by': 'port', 'vid': '10c4', 'pid': 'ea60', 'serial': None, 'port': '1-4.4'}}
    u.save(path, names)
    assert u.load(path) == names
    assert u.load(str(tmp_path / 'none.json')) == {}


def fake_multi(root, ttys, port, vid, pid, serial, product):
    """A USB device with one tty per interface (FT2232: two), each interface numbered."""
    usb = os.path.join(root, 'devices', 'usb1', port.split('.')[0], port)
    for n, tty in enumerate(ttys):
        iface = os.path.join(usb, f'{port}:1.{n}')
        os.makedirs(os.path.join(iface, tty))
        with open(os.path.join(iface, 'bInterfaceNumber'), 'w') as f:
            f.write(f'{n:02d}\n')
        cls = os.path.join(root, 'class', 'tty', tty)
        os.makedirs(cls)
        os.symlink(os.path.join(iface, tty), os.path.join(cls, 'device'))
    for name, value in (('idVendor', vid), ('idProduct', pid), ('serial', serial), ('product', product)):
        with open(os.path.join(usb, name), 'w') as f:
            f.write(value + '\n')


def test_a_device_with_two_ports(tmp_path):
    # two SEN0581 ToFs: FT2232 (two serial ports each, the data on interface 00), serials with a space
    root = str(tmp_path)
    fake_multi(root, ['ttyUSB3', 'ttyUSB4'], '5-2.4', '0403', '6010', '202206 4AC812', 'SIPEED Meta Sense Lite')
    fake_multi(root, ['ttyUSB2', 'ttyUSB5'], '5-2.3', '0403', '6010', '202206 6AE412', 'SIPEED Meta Sense Lite')
    fake_device(root, 'ttyUSB0', '5-2.1', '10c4', 'ea60', 'IMU', 'CP2102')
    plugged = u.devices(root)
    by = {d['tty']: d for d in plugged}
    assert (by['ttyUSB3']['interface'], by['ttyUSB4']['interface']) == ('00', '01')
    assert u.choose(by['ttyUSB3'], plugged)[0] == 'serial'          # its own other port is no twin
    rec = u.record_of(by['ttyUSB3'], 'serial', plugged)
    assert rec['interface'] == '00'
    assert u.rule('tof_a', rec) == ('SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6010", '
                                    'ATTRS{serial}=="202206 4AC812", ENV{ID_USB_INTERFACE_NUM}=="00", '
                                    'SYMLINK+="usb_names/tof_a"')
    assert [d['tty'] for d in plugged if u.matches(rec, d)] == ['ttyUSB3']
    assert 'interface' not in u.record_of(by['ttyUSB0'], 'serial', plugged)   # one port: as before
    assert u.SERIAL_RE.match('202206 4AC812')
    for bad in (' x', 'x ', 'a  b', 'a"b', 'a\\b'):
        assert not u.SERIAL_RE.match(bad)


def test_its_folder_and_records(tmp_path):
    """--dir and --records: the /dev folder, its rules file and alias block, and where the records are."""
    try:
        u.configure('my_robot', str(tmp_path / 'records'))
        assert u.RULES_PATH == '/etc/udev/rules.d/99-my-robot.rules'
        assert u.ALIAS_BEGIN == '# >>> my_robot usb_names >>>'
        assert u.records_path('pc') == str(tmp_path / 'records' / 'pc.json')
        rec = {'by': 'serial', 'vid': '10c4', 'pid': 'ea60', 'serial': 'IMU', 'port': None}
        assert u.rule('imu', rec).endswith('SYMLINK+="my_robot/imu"')
        u.save(u.records_path('pc'), {'imu': rec})          # makes the folder
        assert u.load(u.records_path('pc')) == {'imu': rec}
        with pytest.raises(u.UserError):
            u.configure('My-Robot')
    finally:
        u.configure()
