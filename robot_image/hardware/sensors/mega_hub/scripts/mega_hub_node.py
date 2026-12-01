#!/usr/bin/env python3
"""The Arduino Mega (mega_hub): both GPS and the six IR as ROS 2 topics. bringup.launch.py starts it, named
arduino_mega, under six_leg_bringup's driver_port.py (node mega_port).

    ros2 run mega_hub mega_hub_node.py --ros-args -r __node:=arduino_mega -p port:=/dev/six_leg/arduino_mega \\
        --params-file .../mega_hub.yaml

Topics, in the node's namespace (so /gps_up/fix, /ir_lf/range, ...):
  <gps>/fix         sensor_msgs/NavSatFix, one per GPS (gps_names: gps_up, gps_down) at 5 Hz, in frame <gps>:
                    latitude, longitude, height above the WGS84 ellipsoid, the diagonal covariance from the
                    receiver's horizontal and vertical accuracy. Status -1 and NaN without a fix.
  <ir>/range        sensor_msgs/Range (INFRARED), one per IR (ir_names, A0-A5 in order) at 100 Hz, in frame
                    <ir>: the distance from its voltage, d = ir_scale * V^-ir_exponent; +inf past
                    ir_max_range, -inf under ir_min_range (REP 117). Under about 15 cm the sensor folds back
                    and reads farther: something that close can't be told.
  ~/ir_voltages     std_msgs/Float32MultiArray: the six voltages (A0-A5), 100 Hz, for calibrating.
Stamps: the Mega's time of the data, on this machine's clock: a line through the packets that came with
the least delay over the last 30 s, since the Mega's clock drifts (0.65 % slow on PN54; hub.ClockOffset).

It opens the port exclusively; that restarts the Mega, and packets start about 2 s later with its version.
A protocol other than hub.PROTOCOL is refused. When the port goes away or nothing comes for 1 s it closes
it and tries again every 2 s. The Mega's own counters (once a second) that grow are logged: frames with a
bad checksum, bytes lost from a full input buffer, and packets here with a bad CRC.
"""
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix, NavSatStatus, Range
from std_msgs.msg import Float32MultiArray

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import hub  # noqa: E402

RETRY = 2.0             # s between tries to open the port
SILENT = 1.0            # s without a packet (once the Mega has started) before it starts over
START = 4.0             # s for the Mega to restart and send its first packet
GPS_SERVICES = (NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GLONASS | NavSatStatus.SERVICE_COMPASS |
                NavSatStatus.SERVICE_GALILEO)
IR_NAMES = ['ir_lf', 'ir_lr', 'ir_rf', 'ir_rr', 'ir_arm_l', 'ir_arm_r']


class MegaHubNode(Node):
    def __init__(self):
        super().__init__('arduino_mega')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.port = p('port', '/dev/six_leg/arduino_mega')
        self.gps_names = list(p('gps_names', ['gps_up', 'gps_down']))
        self.ir_names = list(p('ir_names', IR_NAMES))
        self.ir_scale = [float(v) for v in p('ir_scale', [0.6037] * 6)]
        self.ir_exponent = [float(v) for v in p('ir_exponent', [1.16] * 6)]
        self.min_range = float(p('ir_min_range', 0.2))
        self.max_range = float(p('ir_max_range', 1.5))
        self.fov = float(p('ir_field_of_view', 0.1))
        if len(self.gps_names) != 2 or not len(self.ir_names) == len(self.ir_scale) == len(self.ir_exponent) == 6:
            raise RuntimeError('arduino_mega: gps_names needs 2 names; ir_names, ir_scale and ir_exponent 6 each')
        self.pub_fix = [self.create_publisher(NavSatFix, f'{n}/fix', qos_profile_sensor_data) for n in self.gps_names]
        self.pub_range = [self.create_publisher(Range, f'{n}/range', qos_profile_sensor_data) for n in self.ir_names]
        self.pub_volts = self.create_publisher(Float32MultiArray, '~/ir_voltages', qos_profile_sensor_data)
        self.mega_clock = hub.ClockOffset()
        self.counters = None        # the Mega's last status counters, to log the ones that grow
        self.stop = threading.Event()
        self.context.on_shutdown(self.stop.set)     # before rclpy stops: no publishing after it
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    # ---------------- the port
    def run(self):
        import serial
        warned = False
        while not self.stop.is_set():
            try:
                s = serial.Serial(self.port, hub.BAUD, timeout=0.05, exclusive=True)
            except (OSError, serial.SerialException) as e:
                if not warned:
                    self.get_logger().warning(f'{self.port}: {e}; trying again every {RETRY:g} s')
                    warned = True
                self.stop.wait(RETRY)
                continue
            warned = False
            try:
                self.read(s)
            except (OSError, serial.SerialException) as e:
                self.get_logger().warning(f'{self.port}: {e}; starting over')
            finally:
                s.close()
            self.stop.wait(RETRY if not self.stop.is_set() else 0)

    def read(self, s):
        """Packets until the port goes, nothing comes for SILENT s, or the protocol is wrong."""
        reader = hub.Reader()
        opened = time.monotonic()
        last = None                 # when the last packet came
        asked = False
        self.mega_clock = hub.ClockOffset()
        self.counters = None
        while not self.stop.is_set():
            data = s.read(s.in_waiting or 1)
            arrival = self.get_clock().now().nanoseconds
            now = time.monotonic()
            packets = reader.feed(data) if data else []
            for p in packets:
                if not self.on_packet(p, arrival):
                    return
            if packets:
                last = now
            elif last is None and not asked and now - opened > START:
                s.write(hub.command(hub.CMD_VERSION, hub.BOARD))     # its start-up version went missing
                asked = True
            if (last or opened + START) < now - SILENT:
                self.get_logger().warning(f'{self.port}: no packet for {SILENT:g} s; starting over')
                return
            if reader.crc_errors:
                self.get_logger().warning(f'{self.port}: {reader.crc_errors} packets with a bad CRC')
                reader.crc_errors = 0

    def on_packet(self, p, arrival):
        """One packet. False: stop reading (a protocol this node doesn't speak)."""
        if p.type == hub.VERSION:
            protocol, text = p.payload[0], p.payload[1:].decode(errors='replace')
            if protocol != hub.PROTOCOL:
                self.get_logger().error(f'{self.port}: {text}, protocol {protocol}; this node speaks {hub.PROTOCOL}')
                return False
            self.get_logger().info(f'{self.port}: {text}')
            return True
        self.mega_clock.add(arrival, p.t_us)
        stamp = Time(nanoseconds=self.mega_clock.host_ns(p.t_us)).to_msg()
        if p.type == hub.IR and p.source == hub.IR_SOURCE:
            self.publish_ir(hub.ir(p.payload)['adc'], stamp)
        elif p.type == hub.GPS and p.source in (hub.GPS_UP, hub.GPS_DOWN):
            pvt = hub.nav_pvt(p.payload)
            if pvt:
                self.publish_fix(p.source, pvt, stamp)
        elif p.type == hub.STATUS:
            self.check(hub.status(p.payload))
        return True

    # ---------------- messages
    def publish_fix(self, which, pvt, stamp):
        f = hub.navsat(pvt)
        msg = NavSatFix(latitude=f['latitude'], longitude=f['longitude'], altitude=f['altitude'],
                        position_covariance=f['position_covariance'],
                        position_covariance_type=f['position_covariance_type'])
        msg.status.status, msg.status.service = f['status'], GPS_SERVICES
        msg.header.stamp, msg.header.frame_id = stamp, self.gps_names[which]
        self.pub_fix[which].publish(msg)

    def publish_ir(self, adc, stamp):
        volts = [v * hub.IR_VOLTS for v in adc]
        for i, v in enumerate(volts):
            msg = Range(radiation_type=Range.INFRARED, field_of_view=self.fov, min_range=self.min_range,
                        max_range=self.max_range,
                        range=hub.ir_range(v, self.ir_scale[i], self.ir_exponent[i], self.min_range, self.max_range))
            msg.header.stamp, msg.header.frame_id = stamp, self.ir_names[i]
            self.pub_range[i].publish(msg)
        self.pub_volts.publish(Float32MultiArray(data=volts))

    def check(self, st):
        """Log the Mega's counters that grew since its last status."""
        counters = {(name, key): src[key] for name, src in st['sources'].items() for key in ('bad', 'dropped')}
        counters[('commands', 'bad')] = st['cmds_bad']
        if self.counters is not None:
            grown = [f'{name} {key} +{v - self.counters[(name, key)]}' for (name, key), v in counters.items()
                     if v > self.counters.get((name, key), v)]
            if grown:
                self.get_logger().warning(f'{self.port}: ' + ', '.join(grown) +
                                          ' (bad: frames with a bad checksum; dropped: input buffer full)')
        self.counters = counters

    def shutdown(self):
        self.stop.set()
        self.thread.join(timeout=3.0)


def main():
    rclpy.init()
    node = MegaHubNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
