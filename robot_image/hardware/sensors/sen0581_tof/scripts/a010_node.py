#!/usr/bin/env python3
"""One SEN0581 (Sipeed MaixSense-A010) 3D ToF as ROS 2 topics; bringup.launch.py starts one per ToF,
named after it, under six_leg_bringup's driver_port.py.

    ros2 run sen0581_tof a010_node.py --ros-args -r __node:=tof_down_left -p port:=/dev/six_leg/tof_down_left \\
        -p frame_id:=tof_down_left_optical_frame --params-file .../a010.yaml

Topics (private, so /<name>/...):
  ~/depth/image_raw    sensor_msgs/Image 16UC1, mm (0: no distance)
  ~/depth/camera_info  sensor_msgs/CameraInfo: focal lengths from the data sheet's field of view (70 x 60
                       deg), no distortion; not calibrated
  ~/points             sensor_msgs/PointCloud2 x y z (float32, m), only the pixels with a distance
  ~/depth/colored      sensor_msgs/Image rgb8: the depth in colours to look at (turbo: near red, far blue,
                       over color_range; black: no distance). A 16-bit image in mm looks black in a
                       viewer that spreads 0-65535 over black to white.
~/points and ~/depth/colored are only computed while someone subscribes.
All in frame_id, an optical frame (z forward, x right, y down). The pixel value is taken as the depth
along z (not the range along the ray); stamp: when the frame arrived.

It opens the port exclusively (a010.py), sets ISP on, BINN, UNIT and FPS from its parameters and turns
the USB output on (DISP's USB bit; the LCD bit as it was); the module keeps these until it loses power.
When the port goes away or nothing comes for 3 s it closes it and tries again every 2 s. On exit it
turns the USB output off.
"""
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import a010  # noqa: E402

RETRY = 2.0         # s between tries to open and set up the module
SILENT = 3.0        # s without a frame before it starts over


class A010Node(Node):
    def __init__(self):
        super().__init__('a010')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.port = p('port', '')
        self.frame_id = p('frame_id', 'tof_optical_frame')
        self.binn = int(p('binn', 1))
        self.fps = int(p('fps', 10))
        self.unit = int(p('unit', 0))
        self.cloud = bool(p('point_cloud', True))
        near, far = (float(v) for v in p('color_range', [a010.RANGE_MIN, a010.RANGE_MAX]))
        if not self.port:
            raise RuntimeError('a010_node: the port parameter is required')
        if self.binn not in a010.BINNING or not 1 <= self.fps <= 19 or not 0 <= self.unit <= 10:
            raise RuntimeError(f'a010_node: binn {self.binn}, fps {self.fps}, unit {self.unit}: '
                               'binn 1, 2 or 4; fps 1-19; unit 0-10')
        self.pub_image = self.create_publisher(Image, '~/depth/image_raw', qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, '~/depth/camera_info', qos_profile_sensor_data)
        self.pub_cloud = self.create_publisher(PointCloud2, '~/points', qos_profile_sensor_data)
        self.pub_colour = self.create_publisher(Image, '~/depth/colored', qos_profile_sensor_data)
        mm = [0 if v is None else int(round(v * 1000)) for v in a010.lut(self.unit)]
        self.lut_mm = np.array(mm, dtype=np.uint16)
        self.lut_rgb = colour_lut(a010.lut(self.unit), near, far)
        self.rays = {}              # (rows, cols) -> (x/z, y/z) per pixel
        self.tof = a010.A010()
        self.stop = threading.Event()
        self.context.on_shutdown(self.stop.set)     # before rclpy stops: no publishing after it
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    # ---------------- the module
    def setup(self):
        tof = self.tof
        tof.open(self.port)
        before = tof.settings()
        for key, value in (('ISP', 1), ('BINN', self.binn), ('UNIT', self.unit), ('FPS', self.fps)):
            if before.get(key) != value:
                tof.set(key, value)
        tof.usb_output(True)
        self.get_logger().info(f'{self.port}: {a010.BINNING[self.binn]}x{a010.BINNING[self.binn]} at '
                               f'{self.fps}/s, UNIT {self.unit}; was ' +
                               ', '.join(f'{k} {v}' for k, v in before.items()))

    def run(self):
        warned = False
        while not self.stop.is_set():
            try:
                self.setup()
            except a010.ToFError as e:
                if not warned:
                    self.get_logger().warning(f'{e}; trying again every {RETRY:g} s')
                    warned = True
                self.tof.close()
                self.stop.wait(RETRY)
                continue
            warned = False
            last = time.monotonic()
            while not self.stop.is_set():
                frames = self.tof.frames_after(last, 0.5)
                if frames:
                    for f in frames:
                        if self.stop.is_set():
                            break
                        self.publish(f)
                    last = frames[-1].t
                elif self.tof.reader_error or time.monotonic() - last > SILENT:
                    self.get_logger().warning(f'{self.port}: ' + (self.tof.reader_error or
                                              f'no frame for {SILENT:g} s') + '; starting over')
                    break
            self.tof.close()
            self.stop.wait(RETRY if not self.stop.is_set() else 0)

    def shutdown(self):
        self.stop.set()
        self.thread.join(timeout=3.0)
        try:
            self.tof.open(self.port)
            self.tof.usb_output(False)
        except a010.ToFError:
            pass
        self.tof.close()

    # ---------------- messages
    def stamp(self, f):
        """The frame's arrival as ROS time: now, less how long ago it arrived."""
        ns = self.get_clock().now().nanoseconds - int((time.monotonic() - f.t) * 1e9)
        return Time(nanoseconds=ns).to_msg()

    def publish(self, f):
        depth = self.lut_mm[np.frombuffer(f.pixels, dtype=np.uint8)].reshape(f.rows, f.cols)
        stamp = self.stamp(f)
        image = Image(height=f.rows, width=f.cols, encoding='16UC1', is_bigendian=0, step=2 * f.cols,
                      data=depth.tobytes())
        image.header.stamp, image.header.frame_id = stamp, self.frame_id
        self.pub_image.publish(image)
        fx, fy, cx, cy = a010.intrinsics(f.rows, f.cols)
        info = CameraInfo(height=f.rows, width=f.cols, distortion_model='plumb_bob', d=[0.0] * 5,
                          k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
                          r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                          p=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0])
        info.header = image.header
        self.pub_info.publish(info)
        if self.cloud and self.pub_cloud.get_subscription_count():
            self.publish_cloud(f, depth, image.header)
        if self.pub_colour.get_subscription_count():
            rgb = self.lut_rgb[np.frombuffer(f.pixels, dtype=np.uint8)]
            colour = Image(height=f.rows, width=f.cols, encoding='rgb8', is_bigendian=0, step=3 * f.cols,
                           data=rgb.tobytes())
            colour.header = image.header
            self.pub_colour.publish(colour)

    def publish_cloud(self, f, depth, header):
        key = (f.rows, f.cols)
        if key not in self.rays:
            fx, fy, cx, cy = a010.intrinsics(f.rows, f.cols)
            v, u = np.mgrid[0:f.rows, 0:f.cols]
            self.rays[key] = ((u - cx) / fx, (v - cy) / fy)
        rx, ry = self.rays[key]
        z = depth.astype(np.float32) / 1000.0
        ok = z > 0
        xyz = np.stack([rx[ok] * z[ok], ry[ok] * z[ok], z[ok]], axis=-1).astype(np.float32)
        cloud = PointCloud2(height=1, width=len(xyz), is_bigendian=False, point_step=12, row_step=12 * len(xyz),
                            is_dense=True, data=xyz.tobytes(),
                            fields=[PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                                    for i, n in enumerate('xyz')])
        cloud.header = header
        self.pub_cloud.publish(cloud)


def turbo(x):
    """Google's Turbo colour map (its polynomial fit), x in 0..1 -> r, g, b in 0..1."""
    x = np.clip(x, 0.0, 1.0)
    r = 0.13572138 + x * (4.61539260 + x * (-42.66032258 + x * (132.13108234 + x * (-152.94239396 + x * 59.28637943))))
    g = 0.09140261 + x * (2.19418839 + x * (4.84296658 + x * (-14.18503333 + x * (4.27729857 + x * 2.82956604))))
    b = 0.10667330 + x * (12.64194608 + x * (-60.58204836 + x * (110.36276771 + x * (-89.90310912 + x * 27.34824973))))
    return np.clip(np.stack([r, g, b], axis=-1), 0.0, 1.0)


def colour_lut(lut_m, near, far):
    """Pixel value -> rgb8: near red, far blue, no distance black. Turbo from 0.1 to 0.95 only: its
    ends are nearly black, which would look like no distance."""
    out = np.zeros((256, 3), dtype=np.uint8)
    for p, m in enumerate(lut_m):
        if m is not None:
            x = 0.95 - 0.85 * np.clip((m - near) / (far - near), 0.0, 1.0)
            out[p] = (turbo(np.array(x)) * 255).astype(np.uint8)
    return out


def main():
    rclpy.init()
    node = A010Node()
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
