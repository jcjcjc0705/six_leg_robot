#!/usr/bin/env python3
"""Write sim_isaac/scene.usda: the source scene (test04.usd) set up to talk to the robot containers.

    ~/Desktop/isaac_sim_5.1/python.sh sim_isaac/make_scene.py [--source <scene.usd>] [--domain 2]
    ~/Desktop/isaac_sim_5.1/python.sh sim_isaac/make_scene.py --lockstep     # scene_lockstep.usda
    ~/Desktop/isaac_sim_5.1/python.sh sim_isaac/make_scene.py --tick2x       # scene_tick2x.usda
    ~/Desktop/isaac_sim_5.1/python.sh sim_isaac/make_scene.py --gate         # scene_gate.usda

scene.usda has the source as its only sublayer, the source's stage settings (up axis, units,
time codes, default prim), and these opinions over the source's ROS 2 graph (the one
build_test04_usd.py / setup_mit_drive.py create in test_six_leg):

- every isaacsim.ros2.bridge topic gets `--prefix` in front (/joint_states -> /isaac/joint_states,
  so it doesn't collide with the robot's joint_state_broadcaster),
- joint-state subscribers keep only the newest message (isaac_sim_hardware sends one combined
  message per cycle),
- the ROS 2 context uses `--domain` (default: the simulation's ROS domain, SIM_DOMAIN_ID in
  docker/robot.env, else 2), whatever the environment Isaac was started with,
- the source's /colliders scope off: the URDF importer's collision prototypes, which the links
  reference, but which are also live static colliders at the world origin (the importer's
  collision groups keep the robot from touching them; rays, cameras and other objects don't),
- masses added in the URDF by hand since test04 was imported (each limb's DC-DC for now; sim_isaaclab
  robot_config.urdf_added_masses) written over the links' (Isaac Lab's make_usd.py does the same).

--lockstep writes scene_lockstep.usda instead, for stepping from ROS (docs/ARCHITECTURE.md 6.1):
physics and frames both at LOCKSTEP_HZ, so that one frame is exactly one physics step. Played in
real time it would be slow (5 ms of sim per frame), so the real-time scene keeps the source's rates.

--tick2x writes scene_tick2x.usda: physics at LOCKSTEP_HZ and frames at twice that, so the ROS graph
ticks twice per physics step (isaac_motor_control's scheme). One tick publishes the state, the
model outside answers, the next tick writes the command, and the next physics step uses it: no
step service, played with Play.

--gate writes scene_gate.usda, the motors outside Isaac in real time (docs/ARCHITECTURE.md 6.1):
- physics at LOCKSTEP_HZ, GATE_FRAME_HZ time codes per second;
- the step gate, sim_isaac/step_gate.py, as a ScriptNode (inline) in its own graph: before every
  physics step it publishes the state and waits for the motor model node's torques and dampings;
- the graph's own joint path off: its joint state publisher (the gate publishes /isaac/joint_states
  at 100 Hz instead) and its joint command and gain subscribers (so neither the
  ArticulationController nor MitGains runs); odometry stays;
- every drive in torque mode: stiffness 0, damping GATE_DAMPING (until the gate takes over). The
  torques the gate writes (actuation forces) are not capped by PhysX's joint force limit, which
  caps only the drive (here the damping): the motor model node limits them (each package its
  motor's torque, the wheel model its torque_limit). The joints a motor model package drives get
  no force limit on the drive either (GATE_MAX_FORCE, as Isaac Lab's explicit actuators), the
  wheels keep the source's (the URDF's effort);
- each joint's armature from robot/config/actuators.yaml and its motor model package (5.4): the
  rotor inertia times the reduction squared, plus the within-step share of the PD response at the
  joint's nominal gains; the wheels get the within-step term of their velocity loop.
The motor model node runs in the robot stack (bring-up with hardware:=isaac: isaac.sh, sim.sh,
both.sh); without it the gate runs on with damping.

So Isaac Sim needs no set-up of its own: start it any way (isaac-sim.selector.sh, with the ROS 2
bridge), open scene.usda, answer Yes to the ScriptNode warning (MitGains) and press Play. The
source file is not touched; run this again when it changes.
"""

import argparse
import fnmatch
import json
import math
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_SOURCE = os.path.normpath(os.path.join(HERE, '..', '..', 'test_six_leg', 'test04.usd'))
DEFAULT_OUTPUT = os.path.join(HERE, 'scene.usda')
LOCKSTEP_OUTPUT = os.path.join(HERE, 'scene_lockstep.usda')
LOCKSTEP_HZ = 200   # the physics step and the motor model's 5 ms step (ARCHITECTURE 4.4)
TICK2X_OUTPUT = os.path.join(HERE, 'scene_tick2x.usda')
GATE_OUTPUT = os.path.join(HERE, 'scene_gate.usda')
GATE_SCRIPT = os.path.join(HERE, 'step_gate.py')
GATE_FRAME_HZ = 40      # 5 physics steps per frame: 1x with and without the window (6.1)
GATE_DAMPING = 1.0      # N*m*s/rad in every drive until the gate takes over
GATE_MAX_FORCE = 1.0e9  # N*m, the drive's (damping's) force limit on the motor package joints: none
ACTUATORS = os.path.normpath(os.path.join(HERE, '..', 'robot', 'config', 'actuators.yaml'))
PACKAGES = os.path.normpath(os.path.join(HERE, '..', 'actuator_model', 'models'))
BRIDGE = 'isaacsim.ros2.bridge.'
ROBOT_ENV = os.path.normpath(os.path.join(HERE, '..', 'docker', 'robot.env'))


def sim_domain():
    """The simulation's ROS domain: SIM_DOMAIN_ID in docker/robot.env, else 2 (as the scripts)."""
    value = ''
    try:
        with open(ROBOT_ENV) as f:
            for line in f:
                if line.strip().startswith('SIM_DOMAIN_ID='):
                    value = line.split('=', 1)[1].strip()
    except OSError:
        pass
    return int(value) if value else 2


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--source', default=DEFAULT_SOURCE, help='scene to build on (default: %(default)s)')
    ap.add_argument('--domain', type=int, default=sim_domain(),
                    help='ROS domain (default: SIM_DOMAIN_ID of docker/robot.env, now %(default)s)')
    ap.add_argument('--prefix', default='/isaac', help='topic prefix (default: %(default)s)')
    ap.add_argument('--lockstep', action='store_true',
                    help=f'physics and frames at {LOCKSTEP_HZ} Hz; default output scene_lockstep.usda')
    ap.add_argument('--tick2x', action='store_true',
                    help=f'physics {LOCKSTEP_HZ} Hz, frames {2 * LOCKSTEP_HZ} Hz; default output scene_tick2x.usda')
    ap.add_argument('--gate', action='store_true',
                    help=f'the step gate, physics {LOCKSTEP_HZ} Hz, frames {GATE_FRAME_HZ} Hz; default output scene_gate.usda')
    ap.add_argument('--actuators', default=ACTUATORS,
                    help='actuators.yaml for the armatures (--gate; default robot/config/actuators.yaml): '
                         'another one for a scene with other motor model packages')
    ap.add_argument('--output', help='file to write (default: scene.usda, scene_lockstep.usda, '
                                     'scene_tick2x.usda or scene_gate.usda)')
    args = ap.parse_args()
    source = os.path.abspath(os.path.expanduser(args.source))
    output = os.path.abspath(os.path.expanduser(
        args.output or (LOCKSTEP_OUTPUT if args.lockstep else TICK2X_OUTPUT if args.tick2x
                        else GATE_OUTPUT if args.gate else DEFAULT_OUTPUT)))
    if args.lockstep + args.tick2x + args.gate > 1:
        raise SystemExit('--lockstep, --tick2x and --gate are different scenes; pick one')
    if not os.path.exists(source):
        raise SystemExit(f'no such file: {source}')

    from isaacsim import SimulationApp   # pxr comes with the app
    app = SimulationApp({'headless': True})
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdPhysics

    src = Sdf.Layer.FindOrOpen(source)
    if os.path.exists(output):
        os.remove(output)
    layer = Sdf.Layer.CreateNew(output)
    layer.subLayerPaths.append(os.path.relpath(source, os.path.dirname(output)))
    # Stage settings live on the root layer only; a sublayer's are ignored.
    for key in src.pseudoRoot.ListInfoKeys():
        if key not in ('subLayers', 'subLayerOffsets', 'primChildren', 'documentation'):
            layer.pseudoRoot.SetInfo(key, src.pseudoRoot.GetInfo(key))
    # omni_layer names the source's authoring layer by a relative path that means nothing here.
    data = dict(layer.customLayerData)
    data.pop('omni_layer', None)
    layer.customLayerData = data
    layer.documentation = (f'{os.path.basename(source)} for six_leg_robot: ROS 2 topics under '
                           f'{args.prefix}, domain {args.domain}. Written by sim_isaac/make_scene.py; '
                           'edit that, not this.')

    stage = Usd.Stage.Open(layer)
    stage.SetEditTarget(layer)
    if args.lockstep or args.tick2x or args.gate:
        frames = GATE_FRAME_HZ if args.gate else LOCKSTEP_HZ * (2 if args.tick2x else 1)
        stage.SetTimeCodesPerSecond(frames)
        for prim in stage.Traverse():
            if prim.IsA(UsdPhysics.Scene):
                PhysxSchema.PhysxSceneAPI.Apply(prim).CreateTimeStepsPerSecondAttr().Set(LOCKSTEP_HZ)
                print(f'{prim.GetPath()}: physics {LOCKSTEP_HZ} Hz, frames {frames} Hz', flush=True)
        layer.documentation += f' Physics {LOCKSTEP_HZ} Hz, frames {frames} Hz.'
    nodes = 0
    for prim in stage.Traverse():
        node_type = prim.GetAttribute('node:type')
        node_type = str(node_type.Get()) if node_type and node_type.Get() else ''
        if not node_type.startswith(BRIDGE):
            continue
        nodes += 1
        topic = prim.GetAttribute('inputs:topicName')
        if topic and topic.Get():
            old = topic.Get()
            if not old.startswith(args.prefix + '/'):
                new = args.prefix + ('' if old.startswith('/') else '/') + old
                topic.Set(new)
                print(f'{prim.GetPath()}: {old} -> {new}', flush=True)
        if node_type.endswith('ROS2SubscribeJointState') and prim.GetAttribute('inputs:queueSize'):
            prim.GetAttribute('inputs:queueSize').Set(1)
            print(f'{prim.GetPath()}: queueSize 1', flush=True)
        if args.gate and (node_type.endswith('ROS2PublishJointState') or node_type.endswith('ROS2SubscribeJointState')):
            prim.GetAttribute('inputs:execIn').SetConnections([])     # never runs: the gate has the joints
            print(f'{prim.GetPath()}: off (the step gate publishes the joints and takes the torques)', flush=True)
        if node_type.endswith('ROS2Context'):
            if prim.GetAttribute('inputs:useDomainIDEnvVar'):
                prim.GetAttribute('inputs:useDomainIDEnvVar').Set(False)
            if prim.GetAttribute('inputs:domain_id'):
                prim.GetAttribute('inputs:domain_id').Set(args.domain)
            print(f'{prim.GetPath()}: domain {args.domain}', flush=True)
    if nodes == 0:
        print(f'WARNING: no {BRIDGE}* nodes in {source}; nothing will talk to ROS')
    # The URDF importer's collision prototypes: the links reference /colliders/<link>, but the
    # scope itself is live too, a static copy of every collider at the world origin. Its collision
    # groups keep the robot from touching it; rays, depth cameras and other objects do. Off; the
    # links keep theirs, and Isaac Lab, which references only the robot, has no copy either.
    prototypes = stage.GetPrimAtPath('/colliders')
    if prototypes and prototypes.IsActive():
        prototypes.SetActive(False)
        print('/colliders: off (a static copy of the robot\'s colliders at the origin)', flush=True)
    # Masses added in the URDF by hand since test04 was imported (each limb's DC-DC for now), as
    # make_usd.py writes them for Isaac Lab.
    for link, mass in urdf_added_masses().items():
        prims = [p for p in stage.Traverse() if p.GetName() == link and p.HasAPI(UsdPhysics.MassAPI)]
        if len(prims) != 1:
            raise SystemExit(f'{link}: {len(prims)} links with a mass in {source}')
        attr = UsdPhysics.MassAPI(prims[0]).GetMassAttr()
        old_mass = attr.Get()
        attr.Set(mass)
        print(f'{prims[0].GetPath()}: mass {old_mass:.3f} -> {mass:.3f} kg (URDF)', flush=True)
    if args.gate:
        add_gate(stage, args, Gf, PhysxSchema, Sdf, UsdPhysics)
        layer.documentation += f' Step gate (step_gate.py), motors outside Isaac.'
    layer.Save()
    print(f'wrote {output} ({nodes} bridge nodes)', flush=True)
    app.close()


def urdf_added_masses():
    """sim_isaaclab's robot_config.urdf_added_masses(), loaded from its file (pure Python)."""
    import importlib.util
    path = os.path.join(HERE, '..', 'sim_isaaclab', 'six_leg_lab', 'robot_config.py')
    spec = importlib.util.spec_from_file_location('six_leg_robot_config', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.urdf_added_masses()


def joint_armature(name, config, dt):
    """Armature of a joint, kg*m^2, from actuators.yaml and the joint's motor model package (5.4)."""
    wheels = config['wheels']
    if fnmatch.fnmatch(name, wheels['match']):
        return 0.5 * float(wheels['kd']) * dt, 'wheel velocity loop'
    for rule in config['joints']:
        if fnmatch.fnmatch(name, rule['match']):
            package = config['motors'][rule['motor']]
            with open(os.path.join(PACKAGES, package, 'package.json')) as f:
                meta = json.load(f)
            r, kp, kd = float(rule['reduction']), float(rule['kp']), float(rule['kd'])
            # rotor inertia at the motor's output shaft seen through the reduction, plus the share
            # of the PD response inside one step at the joint's gains (the reduction cancels there)
            within = float(meta['within_step']) * (kd * dt / 2 + kp * dt * dt / 6)
            return r * r * float(meta['rotor_inertia']) + within, f'{package}, reduction {r:.3f}'
    return None, 'no motor in actuators.yaml'


def add_gate(stage, args, Gf, PhysxSchema, Sdf, UsdPhysics):
    import yaml

    with open(args.actuators) as f:
        config = yaml.safe_load(f)
    dt = 1.0 / LOCKSTEP_HZ
    root = None
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI) and root is None:
            root = str(prim.GetPath())
        if not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        name = prim.GetName()
        drive = UsdPhysics.DriveAPI.Get(prim, 'angular')
        if drive:
            drive.CreateStiffnessAttr().Set(0.0)
            drive.CreateDampingAttr().Set(GATE_DAMPING * math.pi / 180.0)   # USD angular gains are per degree
            if not fnmatch.fnmatch(name, config['wheels']['match']):
                drive.CreateMaxForceAttr().Set(GATE_MAX_FORCE)
        armature, why = joint_armature(name, config, dt)
        if armature is not None:
            PhysxSchema.PhysxJointAPI.Apply(prim).CreateArmatureAttr().Set(armature)
        print(f'{prim.GetPath()}: torque mode, armature '
              + (f'{armature:.5f} ({why})' if armature is not None else f'unchanged ({why})'), flush=True)
    if root is None:
        raise SystemExit('no articulation root in the scene: nothing for the gate to drive')

    with open(GATE_SCRIPT) as f:
        code = f.read()
    block = (f"DOMAIN = {args.domain}\nPREFIX = {args.prefix!r}\nROOT = {root!r}\n"
             f"PHYSICS_HZ = {LOCKSTEP_HZ}\nFRAME_HZ = {GATE_FRAME_HZ}\n")
    code, count = re.subn(r'(# --- CONFIG.*?---\n).*?(# --- end CONFIG ---)', lambda m: m.group(1) + block + m.group(2),
                          code, flags=re.S)
    if count != 1:
        raise SystemExit(f'{GATE_SCRIPT}: no CONFIG block')

    default = stage.GetDefaultPrim()
    base = (str(default.GetPath()) if default else '') + '/Graph/StepGate'
    T = Sdf.ValueTypeNames
    graph = stage.DefinePrim(base, 'OmniGraph')
    for attr, kind, value in (('evaluationMode', T.Token, 'Automatic'), ('evaluator:type', T.Token, 'execution'),
                              ('fabricCacheBacking', T.Token, 'StageWithoutHistory'),
                              ('fileFormatVersion', T.Int2, Gf.Vec2i(1, 9)),
                              ('pipelineStage', T.Token, 'pipelineStageSimulation')):
        graph.CreateAttribute(attr, kind, custom=False).Set(value)

    def execution(prim, name):
        attr = prim.CreateAttribute(name, T.UInt, custom=True)
        attr.SetCustomDataByKey('isExecution', True)
        return attr

    tick = stage.DefinePrim(base + '/OnPlaybackTick', 'OmniGraphNode')
    tick.CreateAttribute('node:type', T.Token, custom=False).Set('omni.graph.action.OnPlaybackTick')
    tick.CreateAttribute('node:typeVersion', T.Int, custom=False).Set(2)
    for out in ('outputs:deltaSeconds', 'outputs:frame', 'outputs:time'):
        tick.CreateAttribute(out, T.Double, custom=True)
    execution(tick, 'outputs:tick')

    node = stage.DefinePrim(base + '/StepGate', 'OmniGraphNode')
    node.CreateAttribute('node:type', T.Token, custom=False).Set('omni.graph.scriptnode.ScriptNode')
    node.CreateAttribute('node:typeVersion', T.Int, custom=False).Set(2)
    execution(node, 'inputs:execIn').SetConnections([Sdf.Path(base + '/OnPlaybackTick.outputs:tick')])
    node.CreateAttribute('inputs:script', T.String, custom=True).Set(code)
    node.CreateAttribute('inputs:scriptPath', T.Token, custom=True).Set('')
    node.CreateAttribute('inputs:usePath', T.Bool, custom=True).Set(False)
    execution(node, 'outputs:execOut')
    node.CreateAttribute('state:omni_initialized', T.Bool, custom=True)
    print(f'{base}/StepGate: the step gate ({os.path.basename(GATE_SCRIPT)}), articulation {root}, '
          f'domain {args.domain}', flush=True)


if __name__ == '__main__':
    main()
