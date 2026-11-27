#!/usr/bin/env python3
"""Which of six_leg's devices the real robot's stack uses: one USB2CAN per limb (its DM joints and
its wheel or gripper), the IMU and the two LiDARs, each a /dev/six_leg/<name> from robot_image/hardware/udev.

bringup.launch.py calls resolve() for hardware:=real; `docker/scripts/robot.sh devices` runs this
file on the host to show the same table without starting anything:

    python3 six_leg_devices.py [--joints all|<j1,j2,...>] [--devices auto|all] [--launch-args "..."]

devices:=auto  a limb whose adapter isn't plugged in is left out, with its wheel or gripper; the IMU
               and each LiDAR likewise (imu:=auto, lidar:=auto). For a bench or a partly assembled robot.
devices:=all   every device the joints (and imu) ask for must be there, or the stack doesn't start:
               a robot that quietly came up without a leg or its IMU would be worse than none.
Either way, with no device at all there is nothing to start, and it says so. With LiDARs but no
ros2_control device (no limb, no IMU) the stack runs without controller_manager (Plan.ros2_control).
"""
import argparse
import collections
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


def sensor_port(name: str) -> str:
    return f'/dev/six_leg/{name}'


class Plan(collections.namedtuple('Plan', 'joints imu lidars lines')):
    @property
    def ros2_control(self):
        """Whether there is a device for controller_manager: a limb or the IMU (not the LiDARs)."""
        return self.joints != 'none' or self.imu


def can_port(limb: str) -> str:
    """The limb's USB2CAN, as robot_image/hardware/udev/usb_names.py names it."""
    return f'/dev/six_leg/can_{limb}'


class MissingDevices(RuntimeError):
    pass


def resolve(joints='all', devices='auto', imu='auto', ports=None, imu_port=IMU_PORT, lidar='auto',
            lidar_ports=None, exists=os.path.exists):
    """-> Plan(joints for the stack: 'all' or a comma list, whether the IMU is on, the LiDARs to start,
    the table's lines). joints: the wired joints ('all' or a comma list); ports: limb -> path overrides;
    lidar_ports: LiDAR name -> path overrides."""
    if devices not in ('auto', 'all'):
        raise ValueError(f'devices:={devices}: use auto or all')
    for name, value in (('imu', imu), ('lidar', lidar)):
        if value not in ('auto', 'true', 'false'):
            raise ValueError(f'{name}:={value}: use auto, true or false')
    ports = {limb: (ports or {}).get(limb) or can_port(limb) for limb in LIMBS}
    wanted = set(ALL_JOINTS) if joints == 'all' else {j for j in joints.split(',') if j}
    lines, fatal, keep = [], [], []
    for limb, dm in LIMBS.items():
        mine = [j for j in dm + [ENDS[limb]] if j in wanted]
        name = f'can_{limb}'
        if not mine:
            lines.append(f'  {name:10s} {ports[limb]:28s} off (none of its joints in joints)')
        elif exists(ports[limb]):
            keep += mine
            lines.append(f'  {name:10s} {ports[limb]:28s} ok: {", ".join(mine)}')
        else:
            if devices == 'all':
                fatal.append(name)
            lines.append(f'  {name:10s} {ports[limb]:28s} MISSING: ' +
                         ('left out ' if devices == 'auto' else 'needed by ') + ', '.join(mine))
    if imu == 'false':
        imu_on = False
        lines.append(f'  {"imu":10s} {imu_port:28s} off (imu:=false)')
    elif exists(imu_port):
        imu_on = True
        lines.append(f'  {"imu":10s} {imu_port:28s} ok')
    else:
        imu_on = False
        required = imu == 'true' or devices == 'all'
        if required:
            fatal.append('imu')
        lines.append(f'  {"imu":10s} {imu_port:28s} MISSING' + (': needed' if required else ': left out'))
    lidars = []
    for name in LIDARS:
        port = (lidar_ports or {}).get(name) or sensor_port(name)
        if lidar == 'false':
            lines.append(f'  {name:10s} {port:28s} off (lidar:=false)')
        elif exists(port):
            lidars.append((name, port))
            lines.append(f'  {name:10s} {port:28s} ok')
        else:
            required = lidar == 'true' or devices == 'all'
            if required:
                fatal.append(name)
            lines.append(f'  {name:10s} {port:28s} MISSING' + (': needed' if required else ': left out'))
    header = f'Devices (devices:={devices}):'
    if fatal:
        raise MissingDevices('\n'.join([header] + lines + [
            f'Missing: {", ".join(fatal)}. Plug them in and name them '
            '(robot_image/hardware/udev/usb_names.py), or start with devices:=auto.']))
    if not keep and not imu_on and not lidars:
        raise MissingDevices('\n'.join([header] + lines + [
            'Nothing to start: no device is plugged in (or asked for). Plug one in and name it '
            '(robot_image/hardware/udev/usb_names.py), or try the stack on hardware:=mock.']))
    out = 'all' if joints == 'all' and len(keep) == len(ALL_JOINTS) else ','.join(keep) or 'none'
    return Plan(out, imu_on, lidars, [header] + lines)


def main():
    ap = argparse.ArgumentParser(description='The devices the real robot stack would use, from here.')
    ap.add_argument('--joints', default='all')
    ap.add_argument('--devices', default='auto')
    ap.add_argument('--launch-args', default='', help='LAUNCH_ARGS: port_<limb>:=, imu:=, port_imu:=, lidar:= count')
    args = ap.parse_args()
    extra = dict(t.split(':=', 1) for t in shlex.split(args.launch_args) if ':=' in t)
    devices = extra.get('devices', args.devices or 'auto')
    try:
        plan = resolve(extra.get('joints', args.joints or 'all'), devices, extra.get('imu', 'auto'),
                       {limb: extra.get(f'port_{limb}') for limb in LIMBS}, extra.get('port_imu', IMU_PORT),
                       extra.get('lidar', 'auto'), {n: extra.get(f'port_{n}') for n in LIDARS})
    except (MissingDevices, ValueError) as e:
        print(e)
        sys.exit(1)
    print('\n'.join(plan.lines))
    print(f'The stack would start with joints:={plan.joints}, IMU {"on" if plan.imu else "off"}, '
          f'LiDARs: {", ".join(n for n, _ in plan.lidars) or "none"}'
          + ('.' if plan.ros2_control else ', without controller_manager (no limb, no IMU).'))


if __name__ == '__main__':
    main()
