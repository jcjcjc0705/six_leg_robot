#!/usr/bin/env python3
"""Which of six_leg's devices the real robot's stack uses: one USB2CAN per limb (its DM joints and
its wheel or gripper), the IMU, the two LiDARs, the four ToFs and the Arduino Mega (both GPS and the six
IR), each a /dev/six_leg/<name> from robot_image/hardware/udev, and the two RealSense D455, by the USB
serial realsense_d455/config/cameras.yaml gives for each.

bringup.launch.py calls resolve() for hardware:=real; `docker/scripts/robot.sh devices` runs this
file on the host to show the same table without starting anything:

    python3 six_leg_devices.py [--joints all|<j1,j2,...>] [--devices auto|all] [--launch-args "..."]

devices:=auto  a limb whose adapter isn't plugged in is left out, with its wheel or gripper; the IMU,
               each LiDAR, camera and ToF, and the Mega likewise (imu:=auto, lidar:=auto, camera:=auto,
               tof:=auto, mega:=auto).
               For a bench or a partly assembled robot.
devices:=all   every device the joints (and imu) ask for must be there, or the stack doesn't start:
               a robot that quietly came up without a leg or its IMU would be worse than none.
Either way, with no device at all there is nothing to start, and it says so. With LiDARs, cameras, ToFs
or the Mega but no ros2_control device (no limb, no IMU) the stack runs without controller_manager
(Plan.ros2_control).
A camera on USB 2 (480M: a USB 2 port or cable, or a plug not pushed fully in) is started, but the
table says so: it only does low resolutions.
"""
import argparse
import collections
import glob
import os
import shlex
import sys

# limb -> its DM joints in J1..J4 order (ARCHITECTURE.md 5.6, test04 joint names)
LIMBS = {
    'lf': ['base_leg_lf', 'leg_lf1_lf2', 'leg_lf2_lf3', 'leg_lf3_lf4'],
    'lr': ['base_leg_lr', 'leg_lr1_lr2', 'leg_lr2_lr3', 'leg_lr3_lr4'],
    'rf': ['base_leg_rf', 'leg_rf1_rf2', 'leg_rf2_rf3', 'leg_rf3_rf4'],
    'rr': ['base_leg_rr', 'leg_rr1_rr2', 'leg_rr2_rr3', 'leg_rr3_rr4'],
    'arm_l': ['base_arm_l', 'arm_l1_l2', 'arm_l2_l3', 'arm_l3_gripper_l'],
    'arm_r': ['base_arm_r', 'arm_r1_r2', 'arm_r2_r3', 'arm_r3_gripper_r'],
}
# the end device on each limb's bus: a wheel on a leg, a gripper on an arm
ENDS = {'lf': 'leg_lf_wheel', 'lr': 'leg_lr_wheel', 'rf': 'leg_rf_wheel', 'rr': 'leg_rr_wheel',
        'arm_l': 'arm_l_gripper', 'arm_r': 'arm_r_gripper'}
WHEELS = [ENDS[k] for k in ('lf', 'lr', 'rf', 'rr')]
GRIPPERS = [ENDS[k] for k in ('arm_l', 'arm_r')]
ALL_JOINTS = [j for limb in LIMBS.values() for j in limb] + WHEELS + GRIPPERS
IMU_PORT = '/dev/six_leg/imu'
LIDARS = ['lidar_up', 'lidar_down']      # T-mini Plus, above and below the body
CAMERAS = ['camera_front', 'camera_back']  # RealSense D455
TOFS = ['tof_up_left', 'tof_up_right', 'tof_down_left', 'tof_down_right']   # SEN0581, at the floor beside the body
MEGA = 'arduino_mega'                       # mega_hub: both GPS and the six IR, over its USB
GPS = ['gps_up', 'gps_down']                # u-blox MAX-M10S, on the Mega
IRS = [f'ir_{limb}' for limb in ('lf', 'lr', 'rf', 'rr', 'arm_l', 'arm_r')]   # GP2Y0A02 at each ankle, the Mega's A0-A5
REALSENSE_VID = '8086'
CAMERAS_FILE = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'hardware',
                                             'sensors', 'realsense_d455', 'config', 'cameras.yaml'))


def sensor_port(name: str) -> str:
    return f'/dev/six_leg/{name}'


class Plan(collections.namedtuple('Plan', 'joints imu lidars cameras tofs mega lines')):
    @property
    def ros2_control(self):
        """Whether there is a device for controller_manager: a limb or the IMU (not the LiDARs)."""
        return self.joints != 'none' or self.imu


def load_cameras(path=CAMERAS_FILE):
    """realsense_d455's cameras.yaml -> {name: {'serial_no': ..., 'asic_serial': ...}} (no yaml module:
    this runs on the host too)."""
    out, name = {}, None
    try:
        with open(path) as f:
            for line in f:
                text = line.split('#', 1)[0].rstrip()
                if not text.strip():
                    continue
                if not text.startswith(' ') and text.endswith(':'):
                    name = text[:-1].strip()
                    out[name] = {}
                elif name and ':' in text:
                    key, value = text.split(':', 1)
                    out[name][key.strip()] = value.strip().strip('"\'')
    except OSError:
        pass
    return out


def realsense_usb(sys_root='/sys'):
    """[(USB serial, link speed in Mb/s, USB port)] of every RealSense plugged in. On USB 2 a D455 may
    give no serial (''): then nothing tells which camera it is."""
    out = []
    for dev in sorted(glob.glob(os.path.join(sys_root, 'bus', 'usb', 'devices', '*'))):
        def read(name):
            try:
                with open(os.path.join(dev, name)) as f:
                    return f.read().strip()
            except OSError:
                return ''
        if read('idVendor') != REALSENSE_VID:
            continue
        try:
            speed = int(float(read('speed')))
        except ValueError:
            speed = 0
        out.append((read('serial'), speed, os.path.basename(dev)))
    return out


def can_port(limb: str) -> str:
    """The limb's USB2CAN, as robot_image/hardware/udev/usb_names.py names it."""
    return f'/dev/six_leg/can_{limb}'


class MissingDevices(RuntimeError):
    pass


def resolve(joints='all', devices='auto', imu='auto', ports=None, imu_port=IMU_PORT, lidar='auto',
            lidar_ports=None, exists=os.path.exists, camera='auto', cameras=None, usb=None, tof='auto',
            mega='auto'):
    """-> Plan(joints for the stack: 'all' or a comma list, whether the IMU is on, the LiDARs to start,
    the cameras to start, the ToFs to start, the Mega's port or None, the table's lines). joints: the wired joints ('all' or a comma list); ports:
    limb -> path overrides; lidar_ports: LiDAR name -> path overrides; cameras: load_cameras()'s dict
    (default: cameras.yaml); usb: realsense_usb()'s dict (default: this machine's)."""
    if devices not in ('auto', 'all'):
        raise ValueError(f'devices:={devices}: use auto or all')
    for name, value in (('imu', imu), ('lidar', lidar), ('camera', camera), ('tof', tof), ('mega', mega)):
        if value not in ('auto', 'true', 'false'):
            raise ValueError(f'{name}:={value}: use auto, true or false')
    ports = {limb: (ports or {}).get(limb) or can_port(limb) for limb in LIMBS}
    wanted = set(ALL_JOINTS) if joints == 'all' else {j for j in joints.split(',') if j}
    lines, fatal, keep = [], [], []
    for limb, dm in LIMBS.items():
        mine = [j for j in dm + [ENDS[limb]] if j in wanted]
        name = f'can_{limb}'
        if not mine:
            lines.append(f'  {name:14s} {ports[limb]:28s} off (none of its joints in joints)')
        elif exists(ports[limb]):
            keep += mine
            lines.append(f'  {name:14s} {ports[limb]:28s} ok: {", ".join(mine)}')
        else:
            if devices == 'all':
                fatal.append(name)
            lines.append(f'  {name:14s} {ports[limb]:28s} MISSING: ' +
                         ('left out ' if devices == 'auto' else 'needed by ') + ', '.join(mine))
    if imu == 'false':
        imu_on = False
        lines.append(f'  {"imu":14s} {imu_port:28s} off (imu:=false)')
    elif exists(imu_port):
        imu_on = True
        lines.append(f'  {"imu":14s} {imu_port:28s} ok')
    else:
        imu_on = False
        required = imu == 'true' or devices == 'all'
        if required:
            fatal.append('imu')
        lines.append(f'  {"imu":14s} {imu_port:28s} MISSING' + (': needed' if required else ': left out'))
    def serial_sensors(names, switch, arg, overrides):
        """[(name, port)] of the plugged-in ones among names (serial ports, /dev/six_leg/<name>)."""
        found = []
        for name in names:
            port = (overrides or {}).get(name) or sensor_port(name)
            if switch == 'false':
                lines.append(f'  {name:14s} {port:28s} off ({arg}:=false)')
            elif exists(port):
                found.append((name, port))
                lines.append(f'  {name:14s} {port:28s} ok')
            else:
                required = switch == 'true' or devices == 'all'
                if required:
                    fatal.append(name)
                lines.append(f'  {name:14s} {port:28s} MISSING' + (': needed' if required else ': left out'))
        return found
    lidars = serial_sensors(LIDARS, lidar, 'lidar', lidar_ports)
    cams = []
    cameras = load_cameras() if cameras is None else cameras
    usb = realsense_usb() if usb is None else usb
    speeds = {serial: speed for serial, speed, _ in usb if serial}
    for name in CAMERAS:
        info = cameras.get(name, {})
        serial, asic = info.get('serial_no', ''), info.get('asic_serial', '')
        what = f'D455 {serial}' if serial else 'D455'
        required = camera == 'true' or devices == 'all'
        if camera == 'false':
            lines.append(f'  {name:14s} {what:28s} off (camera:=false)')
        elif not serial or not asic:
            if required:
                fatal.append(name)
            lines.append(f'  {name:14s} {what:28s} NOT SET: its serials in realsense_d455/config/cameras.yaml')
        elif asic in speeds:
            cams.append((name, serial))
            speed = speeds[asic]
            lines.append(f'  {name:14s} {what:28s} ok' + (f' (USB {speed}M)' if speed >= 5000 else
                         f', but on USB 2 ({speed}M): low resolutions only. Push the plug fully in, or use a '
                         'USB 3 port and cable'))
        else:
            if required:
                fatal.append(name)
            lines.append(f'  {name:14s} {what:28s} MISSING' + (': needed' if required else ': left out'))
    tofs = serial_sensors(TOFS, tof, 'tof', None)
    megas = serial_sensors([MEGA], mega, 'mega', None)
    for serial, speed, where in usb:
        if not serial:
            lines.append(f'  {"?":14s} {"D455, no serial":28s} at USB {where}, {speed}M: on USB 2 it may not say '
                         'which camera it is. Push the plug fully in, or use a USB 3 port and cable')
    header = f'Devices (devices:={devices}):'
    if fatal:
        raise MissingDevices('\n'.join([header] + lines + [
            f'Missing: {", ".join(fatal)}. Plug them in and name them (serial ports: '
            'robot_image/hardware/udev/usb_names.py; cameras: realsense_d455/config/cameras.yaml), '
            'or start with devices:=auto.']))
    if not keep and not imu_on and not lidars and not cams and not tofs and not megas:
        raise MissingDevices('\n'.join([header] + lines + [
            'Nothing to start: no device is plugged in (or asked for). Plug one in and name it '
            '(robot_image/hardware/udev/usb_names.py), or try the stack on hardware:=mock.']))
    out = 'all' if joints == 'all' and len(keep) == len(ALL_JOINTS) else ','.join(keep) or 'none'
    return Plan(out, imu_on, lidars, cams, tofs, megas[0][1] if megas else None, [header] + lines)


def main():
    ap = argparse.ArgumentParser(description='The devices the real robot stack would use, from here.')
    ap.add_argument('--joints', default='all')
    ap.add_argument('--devices', default='auto')
    ap.add_argument('--launch-args', default='', help='LAUNCH_ARGS: port_<limb>:=, imu:=, port_imu:=, lidar:=, camera:=, tof:=, mega:= count')
    args = ap.parse_args()
    extra = dict(t.split(':=', 1) for t in shlex.split(args.launch_args) if ':=' in t)
    devices = extra.get('devices', args.devices or 'auto')
    try:
        plan = resolve(extra.get('joints', args.joints or 'all'), devices, extra.get('imu', 'auto'),
                       {limb: extra.get(f'port_{limb}') for limb in LIMBS}, extra.get('port_imu', IMU_PORT),
                       extra.get('lidar', 'auto'), {n: extra.get(f'port_{n}') for n in LIDARS},
                       camera=extra.get('camera', 'auto'), tof=extra.get('tof', 'auto'), mega=extra.get('mega', 'auto'))
    except (MissingDevices, ValueError) as e:
        print(e)
        sys.exit(1)
    print('\n'.join(plan.lines))
    print(f'The stack would start with joints:={plan.joints}, IMU {"on" if plan.imu else "off"}, '
          f'LiDARs: {", ".join(n for n, _ in plan.lidars) or "none"}, '
          f'cameras: {", ".join(n for n, _ in plan.cameras) or "none"}, '
          f'ToFs: {", ".join(n for n, _ in plan.tofs) or "none"}, '
          f'Mega {"on" if plan.mega else "off"}'
          + ('.' if plan.ros2_control else ', without controller_manager (no limb, no IMU).'))


if __name__ == '__main__':
    main()
