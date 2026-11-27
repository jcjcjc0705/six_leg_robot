"""robot_image/hardware/udev/cp210x_serial.py without a chip: finding CP210x ports in a fake sysfs,
checking a new serial, and the descriptor it writes (nothing is written to any device)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'hardware', 'udev'))
import cp210x_serial as c  # noqa: E402


def fake_chip(root, tty, port, vid='10c4', serial='0001', bus=1, dev=20):
    usb = os.path.join(root, 'devices', 'usb1', port)
    os.makedirs(os.path.join(usb, f'{port}:1.0', tty))
    for name, value in (('idVendor', vid), ('idProduct', 'ea60'), ('serial', serial), ('busnum', str(bus)),
                        ('devnum', str(dev)), ('product', 'CP2102 USB to UART Bridge Controller')):
        with open(os.path.join(usb, name), 'w') as f:
            f.write(value + '\n')
    cls = os.path.join(root, 'class', 'tty', tty)
    os.makedirs(cls)
    os.symlink(os.path.join(usb, f'{port}:1.0', tty), os.path.join(cls, 'device'))


@pytest.fixture
def sysfs(tmp_path):
    root = str(tmp_path)
    fake_chip(root, 'ttyUSB0', '1-4.2', dev=23)
    fake_chip(root, 'ttyUSB1', '1-4.4', dev=25)
    fake_chip(root, 'ttyUSB2', '1-3', vid='1a86', serial='X')       # a CH340: not a CP210x
    return root


def test_chips(sysfs):
    found = c.chips(sysfs)
    assert [(x['tty'], x['port'], x['address']) for x in found] == [('ttyUSB0', '1-4.2', 23), ('ttyUSB1', '1-4.4', 25)]
    assert c.find_chip('/dev/ttyUSB1', found)['port'] == '1-4.4'
    with pytest.raises(c.Refused):
        c.find_chip('/dev/ttyUSB2', found)


def test_check_serial(sysfs):
    found = c.chips(sysfs)
    c.check_serial('LIDAR-T', found[0], found)
    for bad in ('', 'a b', 'x_y', 'é', 'A' * 33):
        with pytest.raises(c.Refused):
            c.check_serial(bad, found[0], found)
    found[1]['serial'] = 'LIDAR-T'
    with pytest.raises(c.Refused, match='ttyUSB1'):
        c.check_serial('LIDAR-T', found[0], found)


def test_string_descriptor():
    assert c.string_descriptor('AB') == bytes([6, 3, ord('A'), 0, ord('B'), 0])
    assert len(c.string_descriptor('LIDAR-T')) == 2 + 2 * 7


def test_new_serials_fit_usb_names():
    sys.path.insert(0, os.path.dirname(c.__file__))
    import usb_names
    for s in ('IMU01', 'LIDAR-T', 'lidar.bottom'):
        assert c.SERIAL_RE.match(s) and usb_names.SERIAL_RE.match(s)
