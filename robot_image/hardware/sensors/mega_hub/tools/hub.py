#!/usr/bin/env python3
"""The Arduino Mega's packets (firmware/mega_hub/mega_hub.ino): the library behind the AIPC's driver, and a
check.

    python3 hub.py [--port PORT] [--seconds 10] [--monver]
    python3 hub.py --ir             the six IR inputs live, in volts, until Ctrl-C

Packets from the board: AA 55 | type u8 | source u8 | seq u16 | t_us u64 | len u16 | payload | crc u16
(little-endian; crc: CRC-16/CCITT, poly 0x1021, init 0xFFFF, over type..payload). Commands to it:
AA 55 | cmd u8 | target u8 | len u16 | payload | crc u16 (crc over cmd..payload).
Opening the port restarts the Mega: its packets start about 2 s later, with a version packet.
"""
import argparse
import glob
import struct
import sys
import time
from dataclasses import dataclass
from typing import Iterator, List, Optional

PROTOCOL = 1
BAUD = 500000          # the Mega's USB serial port (its CH340)
SYNC = b'\xaa\x55'
VERSION, STATUS, GPS, IR = 1, 2, 16, 32
GPS_UP, GPS_DOWN, IR_SOURCE, BOARD = 0, 1, 2, 255
SOURCES = {GPS_UP: 'gps_up', GPS_DOWN: 'gps_down', IR_SOURCE: 'ir', BOARD: 'board'}
CMD_TO_GPS, CMD_VERSION = 0x80, 0x81
MAX_PAYLOAD = 512
STATUS_FORMAT = '<BI' + '6I' * 3 + 'II'
FIX_TYPES = {0: 'no fix', 1: 'dead reckoning', 2: '2D', 3: '3D', 4: 'GNSS + dead reckoning', 5: 'time only'}


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


@dataclass
class Packet:
    type: int
    source: int
    seq: int
    t_us: int           # the board's time of the data's first byte
    payload: bytes


class Reader:
    """Bytes in, packets out (CRC checked; a bad one is counted and skipped)."""

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.packets = 0

    def feed(self, data: bytes) -> List[Packet]:
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                del self.buf[:max(0, len(self.buf) - 1)]
                return out
            del self.buf[:i]
            if len(self.buf) < 16:
                return out
            length = struct.unpack_from('<H', self.buf, 14)[0]
            if length > MAX_PAYLOAD:
                del self.buf[:1]
                continue
            if len(self.buf) < 18 + length:
                return out
            frame = bytes(self.buf[:18 + length])
            if crc16(frame[2:16 + length]) != struct.unpack_from('<H', frame, 16 + length)[0]:
                self.crc_errors += 1
                del self.buf[:1]
                continue
            del self.buf[:18 + length]
            ptype, source, seq, t_us = struct.unpack_from('<BBHQ', frame, 2)
            self.packets += 1
            out.append(Packet(ptype, source, seq, t_us, frame[16:16 + length]))


def command(cmd: int, target: int, payload: bytes = b'') -> bytes:
    body = struct.pack('<BBH', cmd, target, len(payload)) + payload
    return SYNC + body + struct.pack('<H', crc16(body))


def ubx(cls: int, msg_id: int, payload: bytes = b'') -> bytes:
    body = bytes([cls, msg_id]) + struct.pack('<H', len(payload)) + payload
    a = b = 0
    for x in body:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return b'\xb5\x62' + body + bytes([a, b])


def nav_pvt(frame: bytes) -> Optional[dict]:
    """A UBX frame -> NAV-PVT's main fields, or None for another message."""
    if len(frame) < 8 + 92 or frame[2:4] != b'\x01\x07':
        return None
    (itow, year, month, day, hour, minute, sec, valid, t_acc, nano, fix_type, flags, _flags2, num_sv,
     lon, lat, height, h_msl, h_acc, v_acc, vel_n, vel_e, vel_d, g_speed, head_mot, s_acc, _head_acc,
     p_dop) = struct.unpack_from('<IHBBBBBBIiBBBBiiiiIIiiiiiIIH', frame, 6)
    return dict(itow_ms=itow, utc=(year, month, day, hour, minute, sec), valid=valid, fix_type=fix_type,
                fix_ok=bool(flags & 1), num_sv=num_sv, lat=lat * 1e-7, lon=lon * 1e-7, height_m=height / 1e3,
                h_msl_m=h_msl / 1e3, h_acc_m=h_acc / 1e3, v_acc_m=v_acc / 1e3,
                vel_ned=(vel_n / 1e3, vel_e / 1e3, vel_d / 1e3), ground_speed=g_speed / 1e3,
                head_mot_deg=head_mot * 1e-5, speed_acc=s_acc / 1e3, p_dop=p_dop * 0.01)


def status(payload: bytes) -> dict:
    v = struct.unpack_from(STATUS_FORMAT, payload)
    keys = ('bytes', 'frames', 'bad', 'dropped', 'line_errors', 'since_ms')
    src = {SOURCES[i]: dict(zip(keys, v[2 + 6 * i:8 + 6 * i])) for i in range(3)}
    return dict(protocol=v[0], uptime_ms=v[1], sources=src, cmds_ok=v[-2], cmds_bad=v[-1])


def ir(payload: bytes) -> dict:
    seq, *adc = struct.unpack_from('<B6H', payload)
    return dict(seq=seq, adc=adc)


def find_port() -> Optional[str]:
    for pattern in ('/dev/six_leg/arduino_mega', '/dev/serial/by-id/usb-1a86_USB_Serial*'):
        found = sorted(glob.glob(pattern))
        if found:
            return found[0]
    return None


def read(port: str, seconds: float) -> Iterator[Packet]:
    import serial
    with serial.Serial(port, BAUD, timeout=0.1) as s:
        r = Reader()
        s.write(command(CMD_VERSION, BOARD))
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            for p in r.feed(s.read(4096)):
                yield p
        if r.crc_errors:
            print(f'{r.crc_errors} packets with a bad CRC')


def show_ir(port: str):
    """The six IR inputs live, until Ctrl-C: each one's median over 0.2 s, in volts of the Mega's 5 V."""
    import serial
    with serial.Serial(port, BAUD, timeout=0.05) as s:
        r = Reader()
        window, shown = [], time.monotonic()
        try:
            while True:
                window += [ir(p.payload)['adc'] for p in r.feed(s.read(4096)) if p.type == IR]
                if time.monotonic() - shown >= 0.2:
                    shown = time.monotonic()
                    if window:
                        medians = [sorted(c)[len(c) // 2] for c in zip(*window)]
                        print('  '.join(f'A{i} {v * 5 / 1023:4.2f} V' for i, v in enumerate(medians)), flush=True)
                    else:
                        print('no IR packets', flush=True)
                    window = []
        except KeyboardInterrupt:
            pass


def main():
    ap = argparse.ArgumentParser(description='Check the Arduino Mega: its packets for a while.')
    ap.add_argument('--port', default=None)
    ap.add_argument('--seconds', type=float, default=10.0)
    ap.add_argument('--monver', action='store_true', help='ask both GPS for UBX-MON-VER through the board')
    ap.add_argument('--ir', action='store_true', help='show the six IR inputs live (volts) until Ctrl-C')
    args = ap.parse_args()
    port = args.port or find_port()
    if not port:
        sys.exit('the Arduino Mega is not plugged in')
    if args.ir:
        return show_ir(port)
    counts, last_pvt, last_ir, other = {}, {}, None, {}
    import serial
    with serial.Serial(port, BAUD, timeout=0.1) as s:
        r = Reader()
        s.write(command(CMD_VERSION, BOARD))
        # Opening the port restarts the Mega, and the GPS keep their RX off for a moment after it: ask
        # them 3 s after the first packet.
        monver_at = float('inf') if args.monver else None
        t0 = time.monotonic()
        while time.monotonic() - t0 < args.seconds:
            if monver_at is not None and time.monotonic() >= monver_at:
                for gps in (GPS_UP, GPS_DOWN):
                    s.write(command(CMD_TO_GPS, gps, ubx(0x0A, 0x04)))
                monver_at = None
            for p in r.feed(s.read(4096)):
                if monver_at == float('inf'):
                    monver_at = time.monotonic() + 3
                name = SOURCES.get(p.source, p.source)
                if p.type == VERSION:
                    print(f'version: protocol {p.payload[0]}, {p.payload[1:].decode(errors="replace")}')
                elif p.type == STATUS:
                    st = status(p.payload)
                    print(f'status at {st["uptime_ms"] / 1000:.0f} s: ' + '; '.join(
                        f'{k} {v["frames"]} frames, {v["bad"]} bad, {v["dropped"]} dropped, {v["line_errors"]} '
                        f'line errors, last {"never" if v["since_ms"] == 0xFFFFFFFF else str(v["since_ms"]) + " ms"}'
                        for k, v in st['sources'].items()))
                elif p.type == GPS:
                    pvt = nav_pvt(p.payload)
                    key = (name, 'NAV-PVT' if pvt else f'UBX {p.payload[2]:02X} {p.payload[3]:02X}')
                    counts.setdefault(key, []).append(p.t_us)
                    if pvt:
                        last_pvt[name] = pvt
                    else:
                        other[key] = p.payload
                elif p.type == IR:
                    counts.setdefault(('ir', 'A0-A5'), []).append(p.t_us)
                    last_ir = ir(p.payload)
    print(f'{r.packets} packets, {r.crc_errors} with a bad CRC, in {args.seconds:g} s')
    for (name, what), times in sorted(counts.items()):
        rate = (len(times) - 1) / ((times[-1] - times[0]) / 1e6) if len(times) > 1 and times[-1] > times[0] else 0
        print(f'  {name:8} {what:12} {len(times):5} ({rate:.1f}/s, board time)')
    for name, pvt in sorted(last_pvt.items()):
        print(f'  {name}: {FIX_TYPES.get(pvt["fix_type"], pvt["fix_type"])}, {pvt["num_sv"]} satellites, '
              f'lat {pvt["lat"]:.7f} lon {pvt["lon"]:.7f}, h acc {pvt["h_acc_m"]:.1f} m, UTC {pvt["utc"]}')
    for (name, what), frame in sorted(other.items()):
        if frame[2:4] == b'\x0a\x04':
            print(f'  {name} MON-VER: {frame[6:36].split(bytes(1))[0].decode(errors="replace")}')
        elif frame[2:4] == b'\x05\x01':
            print(f'  {name}: ACK-ACK for {frame[6]:02X} {frame[7]:02X}')
        elif frame[2:4] == b'\x05\x00':
            print(f'  {name}: ACK-NAK for {frame[6]:02X} {frame[7]:02X}')
    if last_ir:
        print(f'  IR: seq {last_ir["seq"]}, ADC {last_ir["adc"]}')


if __name__ == '__main__':
    main()
