"""robot_image/hardware/sensors/ublox_max_m10s/tools/ublox.py: UBX and NMEA from a GPS's UART."""
import math
import os
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'hardware', 'sensors', 'ublox_max_m10s',
                                'tools'))
import ublox  # noqa: E402

GGA = '$GNGGA,,,,,,0,00,99.99,,,,,,*56'


def nmea(body):
    x = 0
    for ch in body:
        x ^= ord(ch)
    return f'${body}*{x:02X}'


def nav_pvt_frame(fix_type=3, flags=0x01):
    payload = struct.pack('<IHBBBBBBIiBBBBiiiiIIiiiiiIIH', 1000, 2026, 12, 1, 12, 0, 0, 0x07, 50, 0, fix_type, flags,
                          0, 9, 1215000000, 250000000, 50000, 30000, 2000, 3000, 0, 0, 0, 0, 0, 100, 0, 150)
    return ublox.ubx(0x01, 0x07, payload.ljust(92, b'\0'))


def test_parser_splits_ubx_and_nmea_and_counts_bad_ones():
    line = nmea('GNRMC,,V,,,,,,,,,,N') + '\r\n'
    bad_line = line.replace('V', 'A', 1)
    frame = nav_pvt_frame()
    broken = bytearray(frame)
    broken[-1] ^= 0xFF
    data = b'\x00junk' + line.encode() + frame + bytes(broken) + bad_line.encode() + line.encode()
    p = ublox.Parser()
    out = p.feed(data[:37]) + p.feed(data[37:])
    assert [k for k, _ in out] == ['nmea', 'ubx', 'nmea']
    assert out[1][1] == frame and p.ubx_bad == 1 and p.nmea_bad == 1


def test_nav_pvt_nav_sat_mon_ver():
    pvt = ublox.nav_pvt(nav_pvt_frame())
    assert pvt['num_sv'] == 9 and pvt['fix_ok'] and math.isclose(pvt['lat'], 25.0)
    sats = [(0, 5, 41, 60, 120, 0, 0x0F), (2, 11, 0, -5, 300, 0, 0x01)]
    payload = struct.pack('<IBBH', 1000, 1, len(sats), 0) + b''.join(struct.pack('<BBBbhhI', *s) for s in sats)
    out = ublox.nav_sat(ublox.ubx(0x01, 0x35, payload))
    assert [(s['gnss'], s['sv'], s['cno'], s['used']) for s in out] == [('GPS', 5, 41, True), ('Galileo', 11, 0, False)]
    ver = ublox.ubx(0x0A, 0x04, b'ROM SPG 5.10 (7b202e)'.ljust(30, b'\0') + b'000A0000'.ljust(10, b'\0') +
                    b'PROTVER=34.10'.ljust(30, b'\0'))
    assert ublox.mon_ver(ver) == 'ROM SPG 5.10 (7b202e), hw 000A0000, PROTVER=34.10'
    assert ublox.nav_pvt(ver) is None and ublox.nav_sat(ver) is None and ublox.mon_ver(nav_pvt_frame()) is None


def test_restart_and_nmea_checksum():
    cold = ublox.gps_restart('cold')
    assert cold[2:4] == b'\x06\x04' and cold[6:10] == bytes([0xFF, 0xFF, 0x02, 0x00])     # GNSS only
    assert ublox.nmea_ok(GGA) and not ublox.nmea_ok(GGA.replace('99', '98', 1)) and not ublox.nmea_ok('$GN*0')


def test_hub_module_is_found_beside():
    hub = ublox.hub_module()
    assert hub is not None and hub.PROTOCOL == 2
