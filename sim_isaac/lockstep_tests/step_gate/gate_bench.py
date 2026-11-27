# The step gate ("等指令節點") and a frame-rate sweep, run inside Isaac Sim with --exec (test version).
#
# Gate: a PhysX pre-step callback. Before every physics step (200 Hz) it reads the joints and the root
# from the tensor API, publishes them with the step number on /isaac/step_state, waits until
# /isaac/step_command answers that step number (models_node.py), writes the efforts and dampings, and
# lets PhysX take the step. The production version is a script node written into the scene by
# make_scene.py (not done yet); the callback and the waiting are the same, so the timing is too.
#
# Sweep: for each frame rate F (physics stays 200 Hz; the timeline is set to F time codes and F frames
# per second, one tick per frame, so a frame covers 1/F s = 200/F steps) it plays the scene from the
# start, settles WARM s of sim, then measures MEAS s of sim. The PhysX minimum frame rate
# (/persistent/simulation/minFrameRate, default 30: a frame never covers more than 1/30 s, i.e. 6
# steps) is lowered for the test and restored at the end.
#
# Run (ARCHITECTURE.md 6.1). Isaac must use its internal ROS libraries (not started from a shell that
# sourced /opt/ros/jazzy), because the gate uses rclpy inside Isaac:
#   1. dev container (docker/scripts/dev.sh): python3 policy_node.py & python3 models_node.py
#      (models_node needs nssm_synthetic.npz from convert_weights.py, see its header)
#   2. env -i HOME=$HOME DISPLAY=$DISPLAY PATH=/usr/bin:/bin GATE_SCENE=<scene.usda> GATE_DOMAIN=1 \
#        ~/Desktop/isaac_sim_5.1/isaac-sim.sh [--no-window] --exec sim_isaac/lockstep_tests/step_gate/gate_bench.py
# Measured 2026-11-19 (result_*.json): 1.00x at F <= 40 Hz, with and without the window.
import asyncio, json, os, sys, time
import numpy as np
import carb, omni.kit.app, omni.timeline, omni.usd

HERE = os.path.dirname(os.path.abspath(__file__))
SCENE = os.environ.get('GATE_SCENE', os.path.join(HERE, '..', '..', 'scene.usda'))
MODE = os.environ.get('GATE_MODE', 'nowindow')
OUT = os.environ.get('GATE_OUT', f'/tmp/step_gate_result_{MODE}.json')
FRAME_RATES = [100, 50, 40, 25, 20, 10]
PHYSICS_HZ = 200
WARM, MEAS = 1.0, 4.0           # s of sim
TIMEOUT = 0.1                   # s to wait for the model's answer before falling back to damping
DOMAIN = int(os.environ.get('GATE_DOMAIN', '1'))   # the scene's domain

import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Float64MultiArray, String

ctx = rclpy.Context()
rclpy.init(context=ctx, domain_id=DOMAIN)
node = rclpy.create_node('step_gate', context=ctx)
ex = SingleThreadedExecutor(context=ctx)
ex.add_node(node)
pub_state = node.create_publisher(Float64MultiArray, '/isaac/step_state', 1)
pub_names = node.create_publisher(String, '/isaac/step_names', 1)
LATEST = {'cmd': None}
node.create_subscription(Float64MultiArray, '/isaac/step_command',
                         lambda m: LATEST.__setitem__('cmd', m.data), 1)

G = {'active': False, 'art': None, 'k': 0, 'steps': [], 'timeouts': 0}


def on_step(dt):
    if not G['active']:
        return
    art, n, idx = G['art'], G['n'], G['idx']
    t0 = time.perf_counter()
    q = art.get_dof_positions(); dq = art.get_dof_velocities()
    root = art.get_root_transforms(); rv = art.get_root_velocities()
    k = G['k']
    pub_state.publish(Float64MultiArray(data=[float(k), k / PHYSICS_HZ] + q[0].tolist() + dq[0].tolist()
                                        + root[0].tolist() + rv[0].tolist()))
    t1 = time.perf_counter()
    deadline = t1 + TIMEOUT
    got = None
    while True:
        c = LATEST['cmd']
        if c is not None and int(c[0]) == k:
            got = c
            break
        rem = deadline - time.perf_counter()
        if rem <= 0:
            break
        ex.spin_once(timeout_sec=min(rem, 0.002))
    t2 = time.perf_counter()
    if got is None:
        G['timeouts'] += 1
        tau = np.zeros((1, n), np.float32); damp = np.ones((1, n), np.float32)
    else:
        tau = np.asarray(got[1:1 + n], np.float32).reshape(1, n)
        damp = np.asarray(got[1 + n:1 + 2 * n], np.float32).reshape(1, n)
    art.set_dof_actuation_forces(tau, idx)
    art.set_dof_dampings(damp, idx)
    t3 = time.perf_counter()
    G['steps'].append((k, t0, t1, t2, t3))
    G['k'] = k + 1


async def frames(n):
    app = omni.kit.app.get_app()
    for _ in range(n):
        await app.next_update_async()


async def run(fr, rate_limit, fast):
    app = omni.kit.app.get_app()
    settings = carb.settings.get_settings()
    tl = omni.timeline.get_timeline_interface()
    stage = omni.usd.get_context().get_stage()
    from pxr import PhysxSchema
    tl.stop()
    await frames(3)
    stage.SetEditTarget(stage.GetSessionLayer())
    stage.SetTimeCodesPerSecond(fr)
    tl.set_time_codes_per_second(fr)   # the timeline keeps its own copy once it has played
    tl.set_target_framerate(fr)         # otherwise the runloop runs a multiple of tcps above its default target
    tl.set_ticks_per_frame(1)
    PhysxSchema.PhysxSceneAPI(stage.GetPrimAtPath('/physicsScene')).CreateTimeStepsPerSecondAttr().Set(PHYSICS_HZ)
    settings.set_bool('/app/runLoops/main/rateLimitEnabled', rate_limit)
    settings.set_int('/app/runLoops/main/rateLimitFrequency', fr)
    tl.set_fast_mode(fast)              # fast: don't sleep to the target frame rate (shows the headroom)
    G.update(active=False, art=None, k=0, steps=[], timeouts=0)
    LATEST['cmd'] = None
    tl.play()
    await frames(2)
    import omni.physics.tensors as tensors
    view = tensors.create_simulation_view('numpy')
    view.set_subspace_roots('/')
    art = view.create_articulation_view(G['root'])
    n = art.shared_metatype.dof_count
    names = list(art.shared_metatype.dof_names)
    idx = np.arange(art.count, dtype=np.int32)
    art.set_dof_stiffnesses(np.zeros((1, n), np.float32), idx)
    G.update(view=view, art=art, n=n, idx=idx, names=names)
    pub_names.publish(String(data=json.dumps(names)))
    await frames(2)
    G['active'] = True
    frame_log = []
    while G['k'] < (WARM + MEAS) * PHYSICS_HZ:
        await app.next_update_async()
        frame_log.append((time.perf_counter(), G['k']))
        if len(frame_log) % 20 == 0:
            pub_names.publish(String(data=json.dumps(names)))
    G['active'] = False
    tl.pause()
    await frames(2)
    k0 = int(WARM * PHYSICS_HZ)
    fr_in = [(t, k) for t, k in frame_log if k >= k0]
    wall = fr_in[-1][0] - fr_in[0][0]
    sim = (fr_in[-1][1] - fr_in[0][1]) / PHYSICS_HZ
    st = [s for s in G['steps'] if s[0] >= k0]
    med = lambda x: float(np.median(x)) * 1e3
    gaps = [st[i + 1][1] - st[i][4] for i in range(len(st) - 1)]
    per_frame = 1000.0 * wall / max(1, len(fr_in) - 1)
    steps_pf = (fr_in[-1][1] - fr_in[0][1]) / max(1, len(fr_in) - 1)   # measured, not assumed
    in_gate = med([s[4] - s[1] for s in st])
    physics = float(np.percentile(gaps, 25)) * 1e3 if gaps else float('nan')   # in-frame gaps are the short ones
    r = dict(frame_rate=fr, rate_limit=rate_limit, fast=fast, steps_per_frame=steps_pf, tcps=tl.get_time_codes_per_second(), target=tl.get_target_framerate(), ticks_per_frame=tl.get_ticks_per_frame(), speed=sim / wall,
             frame_ms=per_frame, wait_ms=med([s[3] - s[2] for s in st]), read_publish_ms=med([s[2] - s[1] for s in st]),
             apply_ms=med([s[4] - s[3] for s in st]), gate_ms=in_gate, physics_ms=physics,
             other_ms=per_frame - steps_pf * (in_gate + physics), timeouts=G['timeouts'],
             z=float(G['art'].get_root_transforms()[0][2]))
    print('[gate] ' + json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()}), flush=True)
    return r


async def go():
    app = omni.kit.app.get_app()
    await omni.usd.get_context().open_stage_async(SCENE)
    await frames(30)
    carb.settings.get_settings().set('/app/omni.graph.scriptnode/opt_in', True)
    from pxr import PhysxSchema, UsdPhysics
    stage = omni.usd.get_context().get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    for p in stage.Traverse():
        if p.HasAPI(UsdPhysics.ArticulationRootAPI) and 'root' not in G:
            G['root'] = str(p.GetPath())
        if p.IsA(UsdPhysics.RevoluteJoint) and p.GetName().endswith(('3_lf4', '3_lr4', '3_rf4', '3_rr4')):
            PhysxSchema.PhysxJointAPI.Apply(p).CreateArmatureAttr().Set(0.00129)   # 5.4 in-step term
    from omni.physx import get_physx_interface
    G['sub'] = get_physx_interface().subscribe_physics_on_step_events(on_step, True, 0)
    print(f'[gate] mode {MODE}, articulation {G["root"]}, waiting 5 s for the model nodes', flush=True)
    t_end = time.time() + 5
    while time.time() < t_end:
        await app.next_update_async()
    settings = carb.settings.get_settings()
    MIN_FR = '/persistent/simulation/minFrameRate'
    orig_min = settings.get(MIN_FR)
    settings.set_int(MIN_FR, 5)      # default caps a frame at 1/minFrameRate of sim (6 steps); persistent, restored below
    print(f'[gate] minFrameRate {orig_min} -> {settings.get(MIN_FR)} for the test', flush=True)
    results = []
    try:
        for fr in FRAME_RATES:
            results.append(await run(fr, False, True))
        ok = [r['frame_rate'] for r in results if r['speed'] >= 1.05]
        for fr in sorted(ok, reverse=True)[:2]:
            results.append(await run(fr, True, False))
    finally:
        settings.set(MIN_FR, orig_min)
        print(f'[gate] minFrameRate restored to {settings.get(MIN_FR)}', flush=True)
    json.dump(results, open(OUT, 'w'), indent=1)
    print('[gate] done', flush=True)
    omni.timeline.get_timeline_interface().stop()
    await frames(5)
    os._exit(0)

asyncio.ensure_future(go())
