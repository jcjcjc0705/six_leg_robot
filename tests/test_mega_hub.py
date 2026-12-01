"""robot_image/hardware/boards/mega_hub/tools/hub.py: the sensor hub protocol (version 3), the board's clock on
the host's, and Link (set-up again at the board's start, listeners) on a made-up port."""
import os
import random
import struct
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'hardware',
                                'boards', 'mega_hub', 'tools'))
import hub  # noqa: E402


def packet(ptype, source, seq, t_us, payload):
    body = struct.pack('<BBHQH', ptype, source, seq, t_us, len(payload)) + payload
    return hub.SYNC + body + struct.pack('<H', hub.crc16(body))


def analog_payload(seq, volts):
    pins = sorted(volts)
    return struct.pack('<BH', seq, hub.pins_mask(pins)) + b''.join(struct.pack('<H', volts[p]) for p in pins)


def status_payload():
    uarts = [(38400, 1000, 20, 0), (0, 0, 0, 0), (115200, 5, 1, 2)]
    return struct.pack(hub.STATUS_FORMAT, 3, 12345, *[v for u in uarts for v in u],
                       hub.pins_mask([0, 1, 2]), 5, 10, 777, 9, 1)


def test_crc16_is_ccitt_false():
    assert hub.crc16(b'123456789') == 0x29B1        # the CRC-16/CCITT-FALSE check value, as the firmware's


def test_reader_skips_noise_and_bad_crc_across_reads():
    good = packet(hub.ANALOG, hub.ANALOG_SOURCE, 7, 123456, analog_payload(3, {0: 0, 2: 250, 5: 2400, 15: 5000}))
    bad = bytearray(good)
    bad[-1] ^= 0xFF
    r = hub.Reader()
    out = r.feed(b'\x00\xaa' + bytes(bad) + good[:10]) + r.feed(good[10:])
    assert len(out) == 1 and r.crc_errors == 1
    p = out[0]
    assert (p.type, p.source, p.seq, p.t_us) == (hub.ANALOG, hub.ANALOG_SOURCE, 7, 123456)
    assert hub.analog(p.payload) == {'seq': 3, 'volts': {0: 0.0, 2: 0.25, 5: 2.4, 15: 5.0}}      # sent in mV


def test_commands():
    c = hub.command(hub.CMD_VERSION, hub.BOARD)
    assert c[:6] == hub.SYNC + bytes([0x81, 0xFF, 0, 0])
    assert struct.unpack('<H', c[6:])[0] == hub.crc16(c[2:6])
    assert hub.uart_set(2, 38400)[2:10] == bytes([0x82, 2, 4, 0]) + struct.pack('<I', 38400)
    assert hub.analog_set([0, 1, 5], 5, 10)[2:12] == bytes([0x83, 0xFF, 6, 0]) + struct.pack('<HHH', 0b100011, 5, 10)
    with pytest.raises(ValueError):
        hub.pins_mask([16])


def test_pins_and_status():
    assert hub.parse_pins('0-5') == [0, 1, 2, 3, 4, 5]
    assert hub.parse_pins('A8, A3,10-11') == [3, 8, 10, 11]
    assert hub.mask_pins(hub.pins_mask([15, 0, 7])) == [0, 7, 15]
    st = hub.status(status_payload())
    assert st['protocol'] == 3 and st['uptime_ms'] == 12345
    assert st['uarts'][1] == {'baud': 38400, 'bytes': 1000, 'packets': 20, 'full': 0}
    assert st['uarts'][2]['baud'] == 0 and st['uarts'][3]['full'] == 2
    assert st['analog'] == {'pins': [0, 1, 2], 'sample_ms': 5, 'period_ms': 10, 'packets': 777}
    assert (st['cmds_ok'], st['cmds_bad']) == (9, 1)
    assert hub.byte_us(38400) == pytest.approx(260.4, abs=0.1)


def test_clock_offset_follows_drift_and_ignores_late_uart_packets():
    rng = random.Random(1)
    c = hub.ClockOffset()
    ahead, drift = 1000 * 10**9, 0.0065         # the host 1000 s ahead; the board 0.65 % slow (a Mega measured)

    def host(board_us):
        return ahead + int(board_us * 1000 * (1 + drift))
    for k in range(4000):                       # 40 s of analog packets at 100 Hz, 1-4 ms on the way
        board_us = 1_000_000 + 10_000 * k
        c.add(host(board_us) + rng.randint(1_000_000, 4_000_000), board_us)
        if k % 20 == 0:                         # a UART packet every 0.2 s, stamped with its first byte, 28 ms back
            c.add(host(board_us) + 2_000_000, board_us - 28_000)
    t = 1_000_000 + 10_000 * 3999
    for board_us in (t, t - 28_000):            # within 0.3 ms of the least delay
        assert abs(c.host_ns(board_us) - (host(board_us) + 1_000_000)) < 300_000


def test_clock_offset_starts_over_when_the_board_restarts():
    c = hub.ClockOffset()
    for k in range(300):
        c.add(10**12 + k * 10**7, 5_000_000 + k * 10_000)
    c.add(7 * 10**9, 1000)                      # its time back by 8 s: it restarted
    assert c.host_ns(1000) == 7 * 10**9


class FakePort:
    """What Link reads: the given chunks, then an error that ends its reader."""

    def __init__(self, chunks):
        self.chunks, self.written = list(chunks), b''
        self.in_waiting = 0

    def read(self, _n):
        if not self.chunks:
            raise OSError('unplugged')
        return self.chunks.pop(0)

    def write(self, data):
        self.written += data

    def close(self):
        pass


def test_link_sets_the_board_up_at_its_start_and_hands_out_the_data():
    version = packet(hub.VERSION, hub.BOARD, 0, 10, bytes([3]) + b'mega_hub 0.3.0')
    uart = packet(hub.UART, 2, 1, 2000, b'$GNGGA,')
    other = packet(hub.UART, 1, 2, 2100, b'xyz')
    volts = packet(hub.ANALOG, hub.ANALOG_SOURCE, 3, 3000, analog_payload(0, {0: 1200, 1: 300}))
    status = packet(hub.STATUS, hub.BOARD, 4, 4000, status_payload())
    port = FakePort([version + uart[:5], uart[5:] + other + volts + status])
    link = hub.Link()
    link.uarts[2] = 38400                       # wanted before the port opened
    link.analog_pins = [0, 1]
    got_uart, got_analog = [], []
    link.on_uart(2, lambda data, t_us, now: got_uart.append((data, t_us)))
    link.on_analog(lambda v, t_us, now: got_analog.append((v, t_us)))
    link._serial = port
    link._run()
    assert link.error == 'unplugged' and link.version == (3, 'mega_hub 0.3.0')
    assert port.written == hub.uart_set(2, 38400) + hub.analog_set([0, 1])      # at its version packet
    assert got_uart == [(b'$GNGGA,', 2000)]                                     # Serial2's only
    assert got_analog == [({0: 1.2, 1: 0.3}, 3000)]
    assert bytes(link.tail[1]) == b'xyz' and link.uart_bytes[2] == 7
    assert link.status['analog']['packets'] == 777 and link.clock.fit is not None
    link.set_uart(2, 0)
    assert 2 not in link.uarts and port.written.endswith(hub.uart_set(2, 0))
    link.write(1, bytes(300))                   # 256 a command
    assert port.written.endswith(hub.command(hub.CMD_UART_WRITE, 1, bytes(44)))


def test_link_stops_with_a_reason_on_an_old_protocol_board():
    """Firmware 0.2.0 (protocol 2) sends its IR as type 32 too, in another layout: no reading it as analog."""
    version = packet(hub.VERSION, hub.BOARD, 0, 10, bytes([2]) + b'mega_hub 0.2.0')
    old_ir = packet(hub.ANALOG, 2, 1, 2000, struct.pack('<B6H', 0, 430, 320, 50, 380, 30, 0))
    link = hub.Link()
    link._serial = FakePort([version + old_ir])
    link._run()
    assert link.wrong_protocol == 2 and 'protocol 2' in link.error and not link.analog


def test_link_counts_a_packet_it_cannot_read_and_goes_on():
    version = packet(hub.VERSION, hub.BOARD, 0, 10, bytes([3]) + b'mega_hub 0.3.0')
    short = packet(hub.ANALOG, hub.ANALOG_SOURCE, 1, 2000, struct.pack('<BH', 0, 0b111) + b'\x01\x00')   # 3 pins, 1 value
    good = packet(hub.ANALOG, hub.ANALOG_SOURCE, 2, 3000, analog_payload(0, {0: 1000}))
    link = hub.Link()
    link._serial = FakePort([version + short + good])
    link._run()
    assert link.bad_packets == 1 and link.analog[-1][1] == {0: 1.0} and link.error == 'unplugged'


def test_link_stops_with_a_reason_when_a_listener_fails():
    version = packet(hub.VERSION, hub.BOARD, 0, 10, bytes([3]) + b'mega_hub 0.3.0')
    good = packet(hub.ANALOG, hub.ANALOG_SOURCE, 2, 3000, analog_payload(0, {0: 1000}))
    link = hub.Link()
    link.on_analog(lambda v, t_us, now: 1 / 0)
    link._serial = FakePort([version + good])
    link._run()
    assert link.error.startswith('ZeroDivisionError')
