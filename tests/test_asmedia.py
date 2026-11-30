"""robot_image/hardware/udev/asmedia.py on a made-up sysfs: PN54's ASMedia controller with a D455 on it, and
an AMD one that it leaves alone."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'hardware', 'udev'))
import asmedia as a  # noqa: E402

ASMEDIA, AMD = '0000:62:00.0', '0000:68:00.0'


def write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        f.write(text)


def read(path):
    with open(path) as f:
        return f.read().strip()


@pytest.fixture
def sysfs(tmp_path):
    root = str(tmp_path / 'sys')
    for addr, vendor, parent in ((ASMEDIA, '0x1b21', '0000:00:02.2'), (AMD, '0x1022', '0000:00:08.3')):
        dev = os.path.join(root, 'devices', 'pci0000:00', parent, addr)
        write(os.path.join(dev, 'vendor'), vendor + '\n')
        write(os.path.join(dev, 'class'), '0x0c0330\n')
        os.makedirs(os.path.join(root, 'bus', 'pci', 'devices'), exist_ok=True)
        os.symlink(dev, os.path.join(root, 'bus', 'pci', 'devices', addr))
    link = os.path.join(root, 'devices', 'pci0000:00', '0000:00:02.2', ASMEDIA, 'link')
    write(os.path.join(link, 'l1_1_aspm'), '1\n')
    write(os.path.join(link, 'l1_2_aspm'), '1\n')
    write(os.path.join(root, 'devices', 'pci0000:00', '0000:00:08.3', AMD, 'link', 'l1_aspm'), '1\n')
    usb = os.path.join(root, 'bus', 'usb', 'devices')
    os.makedirs(usb)
    for name, parent, vid, pid, product, speed in (
            ('2-1', f'0000:00:02.2/{ASMEDIA}/usb2/2-1', '8086', '0b5c', 'Intel(R) RealSense(TM) Depth Camera 455',
             '5000'),
            ('2-1:1.0', f'0000:00:02.2/{ASMEDIA}/usb2/2-1/2-1:1.0', '', '', '', ''),
            ('usb2', f'0000:00:02.2/{ASMEDIA}/usb2', '1d6b', '0003', 'xHCI Host Controller', '10000'),
            ('5-3.7', f'0000:00:08.3/{AMD}/usb5/5-3/5-3.7', '10c4', 'ea60', 'CP2102 USB to UART', '12')):
        dev = os.path.join(root, 'devices', 'pci0000:00', parent)
        os.makedirs(dev, exist_ok=True)
        for key, value in (('idVendor', vid), ('idProduct', pid), ('product', product), ('speed', speed)):
            if value:
                write(os.path.join(dev, key), value + '\n')
        os.symlink(dev, os.path.join(usb, name))
    for name in ('unbind', 'bind'):
        write(os.path.join(root, 'bus', 'pci', 'drivers', 'xhci_hcd', name), '')
    return root


def test_what_is_there(sysfs):
    assert a.controllers(sysfs) == [ASMEDIA]                                  # not the AMD one
    assert a.plugged_in(ASMEDIA, sysfs) == [('2-1', '8086:0b5c', '5000', 'Intel(R) RealSense(TM) Depth Camera 455')]
    assert a.buses(ASMEDIA, sysfs) == [(2, 10000)]
    assert a.l1_states(ASMEDIA, sysfs) == {'l1_1_aspm': '1', 'l1_2_aspm': '1'}
    text = '\n'.join(a.status(sysfs))
    assert ASMEDIA in text and 'Intel(R) RealSense' in text and '5-3.7' not in text and AMD not in text
    assert 'L1.1 1、L1.2 1（開著！）' in text and 'bus 2（USB 3）' in text


def test_power(sysfs, capsys):
    assert a.power(sysfs)
    assert '關掉' in capsys.readouterr().out
    assert a.l1_states(ASMEDIA, sysfs) == {'l1_1_aspm': '0', 'l1_2_aspm': '0'}
    assert a.power(sysfs) and capsys.readouterr().out == ''                   # already off: quiet
    assert read(os.path.join(sysfs, 'bus', 'pci', 'devices', AMD, 'link', 'l1_aspm')) == '1'   # AMD left alone


def test_reset(sysfs):
    driver = os.path.join(sysfs, 'bus', 'pci', 'drivers', 'xhci_hcd')
    assert not a.reset(sysfs, pause=0, settle=0, ask=lambda _q: 'n')          # answered no: nothing done
    assert read(os.path.join(driver, 'unbind')) == ''
    assert a.reset(sysfs, pause=0, settle=0, ask=lambda _q: 'y')
    assert read(os.path.join(driver, 'unbind')) == read(os.path.join(driver, 'bind')) == ASMEDIA
    assert a.l1_states(ASMEDIA, sysfs) == {'l1_1_aspm': '0', 'l1_2_aspm': '0'}   # and the power saving off


# the kernel log as PN54 had it on 2026-11-30 (shortened)
LOG = """Nov 30 17:36:58 pn54 kernel: xhci_hcd 0000:62:00.0: remove, state 4
Nov 30 17:37:00 pn54 kernel: xhci_hcd 0000:62:00.0: new USB bus registered, assigned bus number 1
Nov 30 17:37:00 pn54 kernel: xhci_hcd 0000:62:00.0: new USB bus registered, assigned bus number 2
Nov 30 17:37:01 pn54 kernel: usb 2-1: new SuperSpeed USB device number 2 using xhci_hcd
Nov 30 17:37:01 pn54 kernel: uvcvideo 2-1:1.0: UVC non compliance: disabling control 981ae2, due to error -5
Nov 30 17:37:05 pn54 kernel: usb 5-3.7: new full-speed USB device number 30 using xhci_hcd
Nov 30 17:38:46 pn54 kernel: xhci_hcd 0000:62:00.0: WARN Set TR Deq Ptr cmd failed due to incorrect slot or ep state.
Nov 30 17:38:46 pn54 kernel: uvcvideo 2-1:1.1: Failed to set UVC probe control : -110 (exp. 48).
Nov 30 17:38:47 pn54 kernel: usb 2-1: USB disconnect, device number 2
Nov 30 17:40:17 pn54 kernel: usb 2-1: device descriptor read/8, error -110
Nov 30 17:40:17 pn54 kernel: usb usb2-port1: unable to enumerate USB device
Nov 30 17:41:00 pn54 kernel: usb 12-1: device descriptor read/8, error -110""".splitlines()


def test_kernel_log():
    evs = a.events(ASMEDIA, [1, 2], LOG)
    assert len(evs) == 10                                                     # not 5-3.7, not bus 12
    assert [e[0] for e in evs if e[3]] == ['17:36:58', '17:37:00', '17:37:00']   # the reset
    assert not evs[4][2]                                                      # non compliance: not an error
    assert a.health(evs) == (4, '17:40:17')                                   # after the reset: 4 errors
    assert a.health(evs[:5]) == (0, '')                                       # just after it: fine
