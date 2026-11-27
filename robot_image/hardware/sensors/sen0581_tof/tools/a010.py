#!/usr/bin/env python3
"""DFRobot SEN0581 = Sipeed MaixSense-A010 3D ToF over USB: the library behind a010_ui.py and the driver.

    python3 a010.py --port /dev/six_leg/tof_down_left [--seconds 3]     settings, then frames (USB output on
                                                                         only while it runs)

USB: the module shows up as an FT2232 (0403:6010, "SIPEED Meta Sense Lite"), two serial ports; the
first (interface 00) talks, the second does nothing. The baud rate set on the port makes no
difference (the link is USB, about 100 kB/s whatever it is set to).

AT commands (screamlab/sensor/ToF/SEN0581/通訊協定_AT指令.md), each ending in \\r: AT+X? answers
+X=<v>\\r\\nOK\\r\\n, AT+X=<v> answers OK. ISP (0 stop, 1 run), BINN (1: 100x100, 2: 50x50, 4: 25x25),
DISP (bits: 1 LCD, 2 USB, 4 UART), BAUD (the 4-pin UART), UNIT (0: auto, 1-10 mm), FPS (1-19),
ANTIMMI (-1 off, 0 auto, 1-41 manual).

Frames (with DISP's USB bit): 00 FF, length (u16 LE: the 16 info bytes and the pixels), 16 info bytes,
rows x cols pixels (1 byte each), checksum (the low byte of the sum of every byte before it), DD.
Info: command, output mode, sensor temperature, driver temperature, exposure (4 bytes), error code,
reserved, rows, cols, frame id (u16 LE, 12 bits), ISP version, reserved. A pixel p is a distance:
UNIT 0: (p / 5.1)^2 mm (finer up close); UNIT u: p * u mm. p = 0 and p = 255 carry no distance.

Measured (2026-11-28, PN54): 100x100 frames come at about 10/s whatever FPS asks for above that, the
link carries about 100 kB/s; so FPS 10 at 100x100 loses none.
"""
from __future__ import annotations

import argparse
import collections
import glob
import math
import os
import re
import struct
import sys
import threading
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence

import serial

BAUD = 115200                   # any: the link is USB
FOV_H, FOV_V = 70.0, 60.0       # deg, data sheet
RANGE_MIN, RANGE_MAX = 0.2, 2.5  # m, data sheet
SETTINGS = ('ISP', 'BINN', 'DISP', 'BAUD', 'UNIT', 'FPS', 'ANTIMMI')
DISP_LCD, DISP_USB, DISP_UART = 1, 2, 4
BINNING = {1: 100, 2: 50, 4: 25}        # BINN -> rows = cols
ROBOT_SETTINGS = {'BINN': 1, 'FPS': 10, 'UNIT': 0}   # what the driver sets (README)
HEADER = 20                     # 00 FF, length, 16 info bytes
NOT_TEXT = bytes(b for b in range(256) if not (32 <= b < 127 or b in (10, 13)))   # AT answers are ASCII


class ToFError(Exception):
    pass


def to_mm(p: int, unit: int) -> Optional[float]:
    """A pixel value -> mm, or None when it carries no distance (0, 255)."""
    if p <= 0 or p >= 255:
        return None
    return (p / 5.1) ** 2 if unit == 0 else float(p * unit)


def lut(unit: int) -> List[Optional[float]]:
    """to_mm for all 256 pixel values, in metres."""
    return [None if (mm := to_mm(p, unit)) is None else mm / 1000.0 for p in range(256)]


@dataclass
class Frame:
    t: float                    # host time it arrived
    frame_id: int
    rows: int
    cols: int
    sensor_temp: int            # raw, as the module reports it
    driver_temp: int
    exposure: int               # raw 4 bytes, little-endian
    error: int
    pixels: bytes               # rows * cols, row by row

    def at(self, row: int, col: int) -> int:
        return self.pixels[row * self.cols + col]

    def valid(self) -> int:
        return sum(1 for p in self.pixels if 0 < p < 255)


def frame_bytes(frame_id: int, rows: int, cols: int, pixels: bytes, sensor_temp=83, driver_temp=86,
                exposure=0x10932, error=0) -> bytes:
    """A frame as the module sends it (for tests)."""
    info = struct.pack('<BBBBIBBBBHBB', 0xFF, 0, sensor_temp, driver_temp, exposure, error, 0, rows, cols,
                       frame_id & 0x0FFF, 0x23, 0)
    body = b'\x00\xff' + struct.pack('<H', len(info) + len(pixels)) + info + pixels
    return body + bytes([sum(body) & 0xFF, 0xDD])


class FrameParser:
    """Bytes in, frames out; AT answers (text between frames) are kept apart in `text`, printable
    characters only (so a damaged frame's bytes don't bury an answer or fake an OK)."""

    def __init__(self):
        self.buf = bytearray()
        self.text = bytearray()
        self.frames = 0
        self.checksum_errors = 0

    def feed(self, data: bytes, t: Optional[float] = None) -> List[Frame]:
        t = time.monotonic() if t is None else t
        buf = self.buf
        buf += data
        out = []
        i = 0
        while True:
            j = buf.find(b'\x00\xff', i)
            if j < 0:
                keep = len(buf) - 1 if buf and buf[-1] == 0 else len(buf)
                self.text += bytes(buf[i:keep]).translate(None, NOT_TEXT)
                i = keep
                break
            self.text += bytes(buf[i:j]).translate(None, NOT_TEXT)
            i = j
            if len(buf) - i < 4:
                break
            n = struct.unpack_from('<H', buf, i + 2)[0]
            end = i + 4 + n + 2
            if n < 16 or n > 16 + 100 * 100:
                i += 1
                continue
            if end > len(buf):
                break
            if (sum(buf[i:end - 2]) & 0xFF) != buf[end - 2] or buf[end - 1] != 0xDD:
                self.checksum_errors += 1
                i += 1
                continue
            (_cmd, _mode, s_temp, d_temp, exposure, error, _r1, rows, cols, fid, _isp, _r2) = \
                struct.unpack_from('<BBBBIBBBBHBB', buf, i + 4)
            pixels = bytes(buf[i + HEADER:end - 2])
            if rows * cols == len(pixels):
                self.frames += 1
                out.append(Frame(t, fid & 0x0FFF, rows, cols, s_temp, d_temp, exposure, error, pixels))
            i = end
        del buf[:i]
        if len(self.text) > 4096:
            del self.text[:-4096]
        return out


def answer_value(text: str, key: str) -> Optional[int]:
    m = re.search(rf'\+{key}=\s*(-?\d+)', text)
    return int(m.group(1)) if m else None


def intrinsics(rows: int, cols: int):
    """(fx, fy, cx, cy) in pixels from the data sheet's field of view (no calibration yet)."""
    fx = (cols / 2) / math.tan(math.radians(FOV_H / 2))
    fy = (rows / 2) / math.tan(math.radians(FOV_V / 2))
    return fx, fy, (cols - 1) / 2, (rows - 1) / 2


def find_ports() -> List[str]:
    """/dev/six_leg/tof_* first, then the other USB serial ports."""
    seen, out = set(), []
    for pattern in ('/dev/six_leg/tof_*', '/dev/six_leg/*', '/dev/ttyUSB*', '/dev/ttyACM*'):
        for p in sorted(glob.glob(pattern)):
            real = os.path.realpath(p)
            if real not in seen:
                seen.add(real)
                out.append(p)
    return out


def busy_hint(port: str, e: Exception) -> str:
    text = str(e)
    if 'lock' in text.lower() or 'busy' in text.lower():
        return f'{port} is in use (the robot stack? In its shell: devices, select the ToF, r): {text}'
    return f'{port}: {text}'


class A010:
    """One module. A reader thread splits what it sends into frames and AT answers."""

    HISTORY = 300

    def __init__(self):
        self.ser: Optional[serial.Serial] = None
        self.port = ''
        self.parser = FrameParser()
        self.frames: 'collections.deque[Frame]' = collections.deque(maxlen=self.HISTORY)
        self.bytes_in = 0
        self.reader_error: Optional[str] = None
        self._io = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._new = threading.Condition()

    @property
    def is_open(self) -> bool:
        return self.ser is not None and self.ser.is_open

    def open(self, port: str):
        self.close()
        try:
            self.ser = serial.Serial(port, BAUD, timeout=0.05, write_timeout=1.0, exclusive=True)
        except serial.SerialException as e:
            raise ToFError(busy_hint(port, e)) from e
        self.port = port
        time.sleep(0.2)                 # right after the port opens, the module drops what it gets
        self.ser.reset_input_buffer()
        self.parser = FrameParser()
        self.reader_error = None
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        self._thread = None
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def _reader(self):
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(max(1, self.ser.in_waiting))
            except Exception as e:
                self.reader_error = str(e)
                return
            if not chunk:
                continue
            self.bytes_in += len(chunk)
            frames = self.parser.feed(chunk, time.monotonic())
            if frames:
                with self._new:
                    self.frames.extend(frames)
                    self._new.notify_all()

    def at(self, command: str, timeout: float = 1.0, tries: int = 2) -> str:
        """Send AT<command>, -> its answer (text up to OK or ERROR); sent again once if none comes."""
        if not self.is_open:
            raise ToFError('not connected')
        with self._io:
            for _ in range(tries):
                self.parser.text.clear()
                self.ser.write(f'AT{command}\r'.encode())
                end = time.monotonic() + timeout / tries
                while time.monotonic() < end:
                    text = self.parser.text.decode('ascii', 'replace')
                    if 'OK' in text or 'ERROR' in text:
                        return text.strip()
                    time.sleep(0.02)
            raise ToFError(f'AT{command}: no answer in {timeout:g} s')

    def get(self, key: str) -> Optional[int]:
        return answer_value(self.at(f'+{key}?'), key)

    def settings(self) -> Dict[str, Optional[int]]:
        return {k: self.get(k) for k in SETTINGS}

    def set(self, key: str, value: int) -> int:
        text = self.at(f'+{key}={value}')
        if 'OK' not in text:
            raise ToFError(f'AT+{key}={value}: {text}')
        got = self.get(key)
        if got != value:
            raise ToFError(f'AT+{key}={value}: it reads back {got}')
        return got

    def usb_output(self, on: bool) -> int:
        """Turn the frames over USB on or off, leaving the LCD and UART bits as they are."""
        disp = self.get('DISP') or 0
        new = disp | DISP_USB if on else disp & ~DISP_USB
        return disp if new == disp else self.set('DISP', new)

    def wait_frames(self, n: int, timeout: float) -> List[Frame]:
        end = time.monotonic() + timeout
        with self._new:
            first = self.frames[-1].t if self.frames else 0.0
            got: List[Frame] = []
            while len(got) < n:
                left = end - time.monotonic()
                if left <= 0:
                    break
                self._new.wait(left)
                got = [f for f in list(self.frames) if f.t > first]
            return got[:n]

    def frames_after(self, t: float, timeout: float) -> List[Frame]:
        """The frames that arrived after host time t, waiting up to timeout for one."""
        with self._new:
            new = [f for f in list(self.frames) if f.t > t]
            if not new:
                self._new.wait(timeout)
                new = [f for f in list(self.frames) if f.t > t]
            return new

    def rate(self, window: float = 2.0) -> float:
        frames = list(self.frames)
        now = time.monotonic()
        recent = [f.t for f in frames if f.t > now - window]
        if len(recent) < 2 or recent[-1] <= recent[0]:
            return 0.0
        return (len(recent) - 1) / (recent[-1] - recent[0])


def main():
    ap = argparse.ArgumentParser(description='Check a SEN0581 (MaixSense-A010): settings, then frames.')
    ap.add_argument('--port', default=None, help='default: the first of /dev/six_leg/tof_*')
    ap.add_argument('--seconds', type=float, default=3.0)
    args = ap.parse_args()
    port = args.port or next(iter(find_ports()), None)
    if not port:
        sys.exit('no serial port found')
    tof = A010()
    try:
        tof.open(port)
        s = tof.settings()
        print(f'{port}: ' + ', '.join(f'{k} {v}' for k, v in s.items()))
        disp = s['DISP']
        tof.usb_output(True)
        frames = tof.wait_frames(1000, args.seconds)
        if disp is not None:
            tof.set('DISP', disp)            # as it was
        if len(frames) < 2:
            sys.exit(f'only {len(frames)} frames in {args.seconds:g} s')
        span = frames[-1].t - frames[0].t
        ids = [f.frame_id for f in frames]
        lost = sum(max(0, ((b - a) % 4096) - 1) for a, b in zip(ids, ids[1:]))    # a repeated id loses none
        f = frames[-1]
        lut_m = lut(s['UNIT'] or 0)
        centre = lut_m[f.at(f.rows // 2, f.cols // 2)]
        print(f'{len(frames)} frames, {(len(frames) - 1) / span:.1f}/s, {lost} lost (frame ids), '
              f'{tof.parser.checksum_errors} checksum errors; {f.rows}x{f.cols}, {100 * f.valid() / len(f.pixels):.0f}% '
              f'with a distance, centre {"-" if centre is None else f"{centre:.3f} m"}; temperatures {f.sensor_temp}, '
              f'{f.driver_temp} (raw)')
    except ToFError as e:
        sys.exit(str(e))
    finally:
        tof.close()


if __name__ == '__main__':
    main()
