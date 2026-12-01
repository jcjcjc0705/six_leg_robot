"""six_leg hardware bring-up: every motor and sensor, no features.

    ros2 launch six_leg_bringup bringup.launch.py                      # whole robot, real
    ros2 launch six_leg_bringup bringup.launch.py hardware:=mock       # no hardware
    ros2 launch six_leg_bringup bringup.launch.py joints:=leg_lf1_lf2,leg_lf2_lf3,leg_lf_wheel   # bench
    ros2 launch six_leg_bringup bringup.launch.py joints:=none imu:=true   # the IMU alone
    ros2 launch six_leg_bringup bringup.launch.py hardware:=isaac namespace:=sim mirror:=true
                                                    # the simulated copy in "both" mode

With hardware:=isaac it also starts isaac_sim_hardware's two nodes for the step gate of
scene_gate.usda (docs/ARCHITECTURE.md 6.1): motor_model_node turns the MIT commands into joint
torques every physics step, with the packages robot/config/actuators.yaml names (from `models`);
imu_model_node turns the body's state into the IMU every 2 steps (100 Hz). With the real-time
scene.usda neither has anything to do.

On real hardware the devices are the limbs' USB2CAN adapters (/dev/six_leg/can_<limb>), the IMU
(/dev/six_leg/imu) and the two LiDARs (/dev/six_leg/lidar_up, lidar_down), named with robot_image/hardware/udev/usb_names.py (six_leg_devices.py). It prints
a table of them at start. devices:=auto (default) leaves out a limb whose adapter isn't plugged in,
with its wheel or gripper, and the IMU if it's missing (imu:=auto); devices:=all refuses to start
when anything the joints (or imu) ask for is missing. imu:=true always requires the IMU, imu:=false
leaves it out. Each LiDAR present gets a ydlidar_ros2_driver node (ydlidar_tmini_plus's settings) in the
namespace of its name: /lidar_up/scan, /lidar_down/scan (sensor_msgs/LaserScan, 10 Hz), frame lidar_up or
lidar_down (urdf/six_leg.urdf.xacro). scripts/driver_port.py runs it (node lidar_port), holding the
port locked, and restarts it 2 s after it exits; device_tui's r lets go of the port for tmini_ui.py.
lidar:=true requires both, lidar:=false starts neither. Each RealSense D455 present (by the serials
in realsense_d455/config/cameras.yaml) gets a realsense2_camera node (realsense_d455's d455.yaml)
named after it, under driver_port.py (node camera_port in its namespace): /camera_front/color/image_raw,
/camera_front/depth/image_rect_raw, their camera_info and compressed images, frames camera_front_link
and the optical frames the driver publishes from it; driver_port.py restarts the driver when no
color/camera_info comes in 30 s after it starts; camera:= like lidar:=. Each SEN0581 ToF present
(/dev/six_leg/tof_down_left, ...) gets sen0581_tof's a010_node.py named after it, under driver_port.py
(node tof_port): /tof_down_left/depth/image_raw (16UC1, mm), its camera_info and /tof_down_left/points,
in frame tof_down_left_optical_frame; tof:= like lidar:=. The Arduino Mega (/dev/six_leg/arduino_mega)
gets mega_hub's mega_hub_node.py, named arduino_mega, under driver_port.py (node mega_port in
/arduino_mega): /gps_up/fix and /gps_down/fix (sensor_msgs/NavSatFix, 5 Hz), /ir_lf/range ... /ir_arm_r/range
(sensor_msgs/Range, 100 Hz), each in the frame of its name, and /arduino_mega/ir_voltages; mega:= like
lidar:=. With LiDARs, cameras, ToFs or the Mega but no limb and no IMU there is no ros2_control device,
so no controller_manager either: robot_state_publisher (their frames), the sensors' drivers,
state_monitor and rosbridge.

A device that is plugged in but doesn't start (a motor or the gripper not answering, a DM refusing
to enable) leaves the rest running with devices:=auto: controller_manager keeps going
(hardware_components_initial_state.shutdown_on_initial_state_failure false), every controller has
its own spawner so only the ones on that device stay inactive, and state_monitor reports the
component (diagnostics, and its log) with the command to retry it. With devices:=all such a device
stops the stack. Whenever controller_manager itself exits, the whole launch shuts down, so a stack
never looks alive without it.

The IMU is a ros2_control sensor (IMU_HARDWARE: the real CMP10A, cmp10a_imu_hardware, and the
simulator's); its imu_sensor_broadcaster publishes sensor_msgs/Imu on <namespace>/imu, at the
controller_manager rate.

foxglove (default true) starts state_monitor, which publishes the motors', the IMU's and the LiDARs' state as
<namespace>/diagnostics, and rosbridge on foxglove_port (0: none; one per ROS domain is enough, it
sees every namespace) for Foxglove's Rosbridge connection, ws://<machine>:<port>. The bridge is
read-only unless foxglove_write:=true: it subscribes to any topic but publishes none, calls only
rosapi's services (topic lists and types), and no actions or parameters.

namespace runs the whole stack under it: /sim/joint_states, /sim/mit_controller_<limb>/commands,
/sim/controller_manager, and TF on /sim/tf (so two copies don't fight over the same frames).
mirror (needs a namespace) also starts mirror_commands, which copies every command sent to the
un-namespaced controllers (/mit_controller_<limb>/commands, /wheel_controller/commands) to this
copy's, so one feature program drives the real robot and the simulator at once.

The controllers follow the `joints` argument: one mit_controller per limb that has at least
one wired DM joint (over the wired ones), one wheel_controller over the wired wheels and one
gripper_controller (position, rad of the gripper motor) over the wired grippers, so a partly
assembled robot runs without editing any file. The grippers exist only on real and mock
hardware: the simulators have no joint for them. The joint lists below must match the
hardware mapping in urdf/six_leg.urdf.xacro; each limb's USB2CAN path is port_<limb> (default
/dev/six_leg/can_<limb>).
"""

import os
import sys
import tempfile

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from six_leg_devices import (GPS, GRIPPERS, IMU_PORT, IRS, LIDARS, LIMBS, MEGA, WHEELS, can_port,  # noqa: E402
                             load_cameras, resolve)

GRIPPER_HARDWARE = ('real', 'mock')   # backends with the grippers (urdf/six_leg.urdf.xacro)
PORTS = list(LIMBS)

IMU_HARDWARE = ('isaac', 'real')   # backends with an IMU (urdf/six_leg.urdf.xacro)
CAMERA_STAGGER = 5.0               # s between the cameras' first starts
COMMAND_TIMEOUT = 0.5   # s without a MitCommand before a limb goes to damping
DAMPING_KD = 1.0        # N*m*s/rad while damping

ARGUMENTS = [
    ('hardware', 'real', 'real, mock or isaac'),
    ('namespace', '', 'run the stack under this namespace (the simulated copy in "both" mode: sim)'),
    ('mirror', 'false', 'with a namespace: copy the un-namespaced controller commands to this stack'),
    ('joints', 'all', 'comma-separated wired joints, or all'),
    ('update_rate', '100', 'controller_manager rate, Hz (ARCHITECTURE.md 4.4)'),
    ('wheel_max_velocity', '30.0', 'rad/s'),
    ('wheel_accel', '20.0', 'rad/s^2'),
    ('wheel_decel', '20.0', 'rad/s^2'),
    ('gripper_speed', '20.0', 'rad/s of the gripper motor for every move, 0.1-42'),
    ('use_sim_time', 'false', 'follow /clock'),
    ('models', '/models', 'hardware:=isaac: directory of the motor model packages (actuator_model/models)'),
    ('devices', 'auto', 'hardware:=real: auto = leave out what is not plugged in; all = refuse to start'),
    ('imu', 'auto', 'hardware:=real: the CMP10A IMU; auto = as devices says, true or false'),
    ('port_imu', IMU_PORT, 'the IMU serial port (robot_image/hardware/udev/usb_names.py)'),
    ('imu_axes', 'x y z', 'the IMU axis along base_link x, y and z (cmp10a_imu_hardware README)'),
    ('lidar', 'auto', 'hardware:=real: the two T-mini Plus LiDARs; auto = as devices says, true or false'),
    ('camera', 'auto', 'hardware:=real: the two RealSense D455; auto = as devices says, true or false'),
    ('tof', 'auto', 'hardware:=real: the four SEN0581 ToFs; auto = as devices says, true or false'),
    ('mega', 'auto', 'hardware:=real: the Arduino Mega (both GPS, the six IR); auto = as devices says, true or false'),
    ('foxglove', 'true', 'state_monitor (diagnostics of the motors and sensors) and rosbridge for Foxglove'),
    ('foxglove_port', '9090', "rosbridge's websocket port; 0 = no rosbridge (another stack in this domain has it)"),
    ('foxglove_write', 'false', 'let Foxglove publish topics, call services and set parameters'),
] + [(f'port_{limb}', '', f'USB2CAN of limb {limb}; empty = {can_port(limb)}') for limb in PORTS] + [
    (f'port_{name}', '', f'serial port of {name}; empty = /dev/six_leg/{name}') for name in LIDARS]


def controllers_yaml(joints, update_rate, imu, grippers, strict=False):
    """Write the controller_manager parameters for the wired joints (and the IMU); return the path
    and the names of the controllers to start with the stack (not the IMU's: its spawner remaps it).
    grippers: whether this hardware has the grippers; strict: a device that doesn't start stops
    controller_manager (devices:=all) instead of staying unconfigured."""
    wired = None if joints == 'all' else set(joints.split(','))
    present = (lambda j: wired is None or j in wired)

    manager = {'update_rate': int(update_rate),
               'hardware_components_initial_state': {'shutdown_on_initial_state_failure': bool(strict)},
               'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'}}
    params = {}
    names = ['joint_state_broadcaster']
    for limb, limb_joints in LIMBS.items():
        limb_joints = [j for j in limb_joints if present(j)]
        if limb_joints:
            name = f'mit_controller_{limb}'
            manager[name] = {'type': 'mit_controller/MitController'}
            params[name] = {'joints': limb_joints, 'command_timeout': COMMAND_TIMEOUT,
                            'damping_kd': DAMPING_KD}
            names.append(name)
    wheels = [w for w in WHEELS if present(w)]
    if wheels:
        manager['wheel_controller'] = {'type': 'forward_command_controller/ForwardCommandController'}
        params['wheel_controller'] = {'joints': wheels, 'interface_name': 'velocity'}
        names.append('wheel_controller')
    wired_grippers = [g for g in GRIPPERS if present(g)] if grippers else []
    if wired_grippers:
        manager['gripper_controller'] = {'type': 'forward_command_controller/ForwardCommandController'}
        params['gripper_controller'] = {'joints': wired_grippers, 'interface_name': 'position'}
        names.append('gripper_controller')
    if imu:
        manager['imu_sensor_broadcaster'] = {'type': 'imu_sensor_broadcaster/IMUSensorBroadcaster'}
        params['imu_sensor_broadcaster'] = {'sensor_name': 'imu', 'frame_id': 'base_link'}

    doc = {'/**/controller_manager': {'ros__parameters': manager}}
    doc.update({f'/**/{name}': {'ros__parameters': p} for name, p in params.items()})
    with tempfile.NamedTemporaryFile('w', prefix='six_leg_controllers_', suffix='.yaml',
                                     delete=False) as f:
        yaml.safe_dump(doc, f, sort_keys=False)
    return f.name, names


def launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = get_package_share_directory('six_leg_bringup')
    bringup = get_package_share_directory('robot_bringup')
    imu = arg('hardware') in IMU_HARDWARE
    joints = arg('joints')
    ports = {limb: arg(f'port_{limb}') or can_port(limb) for limb in PORTS}
    notes = []
    lidars = []
    cameras = []
    tofs = []
    mega = None           # the Mega's port
    cm = True             # controller_manager: there is a ros2_control device
    if arg('hardware') == 'real':
        # Only what is plugged in (devices:=auto), or everything asked for (devices:=all).
        plan = resolve(joints, arg('devices').lower(), arg('imu').lower(), ports, arg('port_imu'),
                       arg('lidar').lower(), {n: arg(f'port_{n}') for n in LIDARS},
                       camera=arg('camera').lower(), tof=arg('tof').lower(), mega=arg('mega').lower(),
                       cameras=load_cameras(os.path.join(get_package_share_directory('realsense_d455'),
                                                         'config', 'cameras.yaml')))
        joints, imu, lidars, cameras, tofs, mega = (plan.joints, plan.imu, plan.lidars, plan.cameras, plan.tofs,
                                                    plan.mega)
        cm = plan.ros2_control
        notes.append(LogInfo(msg='\n'.join(plan.lines + (
            [] if cm else ['No limb and no IMU: no controller_manager, only the LiDARs, cameras, ToFs and Mega.']))))
    description_args = ' '.join(
        [f'joints:={joints}', f'imu:={str(imu).lower()}', f'port_imu:={arg("port_imu")}',
         f'"imu_axes:={arg("imu_axes")}"'] +
        [f'port_{limb}:={ports[limb]}' for limb in PORTS] +
        [f'{k}:={arg(k)}' for k in ('wheel_max_velocity', 'wheel_accel', 'wheel_decel', 'gripper_speed')])

    namespace = arg('namespace').strip('/')
    mirror = arg('mirror').lower() in ('true', '1', 'yes')
    if mirror and not namespace:
        raise RuntimeError('mirror:=true needs a namespace (e.g. namespace:=sim)')

    description_file = os.path.join(share, 'urdf', 'six_leg.urdf.xacro')
    if cm:
        controllers_file, names = controllers_yaml(joints, arg('update_rate'), imu,
                                                   arg('hardware') in GRIPPER_HARDWARE,
                                                   strict=arg('devices').lower() == 'all')
        stack = IncludeLaunchDescription(
            os.path.join(bringup, 'launch', 'bringup.launch.py'),
            launch_arguments={
                'description_file': description_file,
                'description_args': description_args,
                'controllers_file': controllers_file,
                'controllers': '',      # spawned below, one spawner each
                'hardware': arg('hardware'),
                'namespace': namespace,
                'use_sim_time': arg('use_sim_time'),
            }.items(),
        )
        # One spawner per controller: a spawner stops at the first controller that doesn't activate,
        # and a device that didn't start must only take its own controllers with it.
        extra = [Node(package='controller_manager', executable='spawner', namespace=namespace,
                      arguments=[name], output='both') for name in names]
    else:
        # The LiDARs alone: robot_bringup always starts controller_manager, which can't run without a
        # ros2_control block, so only robot_state_publisher, for the frames.
        names = []
        xacro = f"xacro {description_file} hardware:={arg('hardware')} {description_args}"
        stack = Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=namespace,
                     parameters=[{'robot_description': ParameterValue(Command(xacro), value_type=str),
                                  'use_sim_time': arg('use_sim_time').lower() in ('true', '1', 'yes')}],
                     output='both')
        extra = []
    if arg('hardware') == 'isaac':
        extra.append(Node(
            package='isaac_sim_hardware', executable='motor_model_node.py', name='motor_models',
            namespace=namespace,
            parameters=[{'config': os.path.join(get_package_share_directory('six_leg_description'),
                                                'config', 'actuators.yaml'),
                         'models': arg('models')}],
            output='both'))
        extra.append(Node(
            package='isaac_sim_hardware', executable='imu_model_node.py', name='imu_model',
            namespace=namespace, output='both'))
    def under(name):
        return f'/{namespace}/{name}' if namespace else f'/{name}'

    def driver(node, name, command, lock='', start_delay=0.0, watch=''):
        """scripts/driver_port.py running command, in the device's namespace (respawned if it exits)."""
        return Node(package='six_leg_bringup', executable='driver_port.py', name=node,
                    namespace=under(name),
                    parameters=[{'command': command, 'lock': lock, 'start_delay': float(start_delay),
                                 'watch': watch}],
                    respawn=True, respawn_delay=2.0, output='both')
    if lidars:
        # The port locked first (the SDK doesn't), then the driver with the shared settings and then
        # the LiDAR's own.
        config = os.path.join(get_package_share_directory('ydlidar_tmini_plus'), 'config')
        exe = os.path.join(get_package_prefix('ydlidar_ros2_driver'), 'lib', 'ydlidar_ros2_driver',
                           'ydlidar_ros2_driver_node')
        for name, port in lidars:
            extra.append(driver('lidar_port', name, [
                exe, '--ros-args', '-r', '__node:=ydlidar', '-r', f'__ns:={under(name)}',
                '--params-file', os.path.join(config, 'tmini_plus.yaml'),
                '--params-file', os.path.join(config, f'{name}.yaml'),
                '-p', f'port:={port}', '-p', f'frame_id:={name}'], lock=port))
    scans = [f'{under(name)}/scan' for name, _ in lidars]
    if cameras:
        # The node is named after the camera, so its topics are /<camera>/color/..., /<camera>/depth/...;
        # serial_no quoted, or it would be read as a number.
        d455 = os.path.join(get_package_share_directory('realsense_d455'), 'config', 'd455.yaml')
        exe = os.path.join(get_package_prefix('realsense2_camera'), 'lib', 'realsense2_camera',
                           'realsense2_camera_node')
        # One at a time, CAMERA_STAGGER s apart: two D455 starting together have hung the USB
        # controller they share (realsense_d455 README). Restarted when no color/camera_info comes as
        # it starts: the driver stays up, publishing nothing, when its camera doesn't answer then.
        for k, (name, serial) in enumerate(cameras):
            extra.append(driver('camera_port', name, start_delay=k * CAMERA_STAGGER, watch='color/camera_info', command=[
                exe, '--ros-args', '-r', f'__node:={name}', '-r', f'__ns:=/{namespace}' if namespace else '__ns:=/',
                '--params-file', d455, '-p', f'camera_name:={name}', '-p', f"serial_no:='{serial}'"]))
    if tofs:
        # a010_node.py opens its port exclusively itself, so driver_port doesn't lock it.
        a010 = os.path.join(get_package_share_directory('sen0581_tof'), 'config', 'a010.yaml')
        exe = os.path.join(get_package_prefix('sen0581_tof'), 'lib', 'sen0581_tof', 'a010_node.py')
        for name, port in tofs:
            extra.append(driver('tof_port', name, [
                exe, '--ros-args', '-r', f'__node:={name}', '-r', f'__ns:=/{namespace}' if namespace else '__ns:=/',
                '--params-file', a010, '-p', f'port:={port}', '-p', f'frame_id:={name}_optical_frame']))
    if mega:
        # mega_hub_node.py opens its port exclusively itself, so driver_port doesn't lock it.
        cfg = os.path.join(get_package_share_directory('mega_hub'), 'config', 'mega_hub.yaml')
        exe = os.path.join(get_package_prefix('mega_hub'), 'lib', 'mega_hub', 'mega_hub_node.py')
        extra.append(driver('mega_port', MEGA, [
            exe, '--ros-args', '-r', f'__node:={MEGA}', '-r', f'__ns:=/{namespace}' if namespace else '__ns:=/',
            '--params-file', cfg, '-p', f'port:={mega}', '-p', f'gps_names:={GPS}', '-p', f'ir_names:={IRS}']))
    if imu:
        # imu_sensor_broadcaster publishes on its own ~/imu; the stack's IMU is <namespace>/imu.
        base = f'/{namespace}' if namespace else ''
        extra.append(Node(
            package='controller_manager', executable='spawner', namespace=namespace,
            arguments=['imu_sensor_broadcaster', '--controller-ros-args',
                       f'-r {base}/imu_sensor_broadcaster/imu:={base}/imu'],
            output='both'))
    # Who this stack is, for `ros2 run six_leg_control experiment` (scripts/stack_info.py).
    extra.append(Node(package='six_leg_bringup', executable='stack_info.py', name='stack_info',
                      namespace=namespace, output='both',
                      parameters=[{'hardware': arg('hardware'), 'mirror': mirror, 'joints': joints,
                                   'lidars': [n for n, _ in lidars] or [''],
                                   'cameras': [n for n, _ in cameras] or [''],
                                   'tofs': [n for n, _ in tofs] or [''], 'mega': bool(mega)}]))
    foxglove = arg('foxglove').lower() in ('true', '1', 'yes')
    bridge = []
    if foxglove:
        order = [j for limb in LIMBS.values() for j in limb] + WHEELS + GRIPPERS
        extra.append(Node(package='six_leg_bringup', executable='state_monitor.py', name='state_monitor',
                          namespace=namespace, parameters=[{'joints': order, 'scans': scans or [''],
                                                                   'cameras': [under(n) for n, _ in cameras] or [''],
                                                                   'tofs': [under(n) for n, _ in tofs] or [''],
                                                                   'gps': [f'{under(n)}/fix' for n in GPS] if mega else [''],
                                                                   'irs': [f'{under(n)}/range' for n in IRS] if mega else [''],
                                                                   'mega': under(MEGA) if mega else ''}],
                          output='both'))
        port = int(arg('foxglove_port'))
        if port:
            # Outside the stack's namespace: Foxglove calls /rosapi/..., and one bridge sees every
            # namespace. Read-only: "[]" matches nothing (rosbridge still allows /rosapi/*).
            write = arg('foxglove_write').lower() in ('true', '1', 'yes')
            locked = {} if write else {'topics_pub_glob': '[]', 'services_glob': '[]',
                                       'actions_glob': '[]', 'params_glob': '[]'}
            # respawn: rosapi dies when Foxglove asks about a node that just exited (a spawner, at
            # start: get_node_details unpacks None), and Foxglove gets no topic list without it.
            bridge.append(Node(package='rosbridge_server', executable='rosbridge_websocket',
                               name='rosbridge_websocket', parameters=[{'port': port, **locked}],
                               respawn=True, respawn_delay=2.0, output='both'))
            bridge.append(Node(package='rosapi', executable='rosapi_node', name='rosapi',
                               parameters=[{k: v for k, v in locked.items() if k != 'actions_glob'}],
                               respawn=True, respawn_delay=2.0, output='both'))
            notes.append(LogInfo(msg=f"Foxglove: Rosbridge connection to ws://<this machine>:{port}"
                                     + (' (it can publish and call services)' if write else ', read-only')))
    # controller_manager gone (a crash, or devices:=all and a device that didn't start): stop the
    # whole stack rather than leave rosbridge and the rest running without it.
    def on_exit(event, _context):
        if os.path.basename(str(event.cmd[0])) == 'ros2_control_node':
            return [LogInfo(msg=f'controller_manager exited ({event.returncode}): stopping the stack'),
                    EmitEvent(event=Shutdown(reason='controller_manager exited'))]
        return None
    if cm:
        notes.append(RegisterEventHandler(OnProcessExit(on_exit=on_exit)))
    if not namespace:
        return notes + bridge + [stack] + extra
    # robot_state_publisher broadcasts on the absolute /tf; keep this copy's frames in its namespace.
    actions = notes + [SetRemap('/tf', 'tf'), SetRemap('/tf_static', 'tf_static'), stack] + extra
    if mirror:
        actions.append(Node(
            package='six_leg_bringup', executable='mirror_commands.py', namespace=namespace,
            parameters=[{'controllers': [n for n in names if n != 'joint_state_broadcaster']}],
            output='both'))
    return bridge + [GroupAction(actions)]


def generate_launch_description():
    declared = [DeclareLaunchArgument(name, default_value=default, description=description)
                for name, default, description in ARGUMENTS]
    return LaunchDescription(declared + [OpaqueFunction(function=launch_setup)])
