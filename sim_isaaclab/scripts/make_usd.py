"""Write the robot's USD for Isaac Lab: the very robot Isaac Sim's scenes use (pure Python, no Isaac).

    python3 sim_isaaclab/scripts/make_usd.py [--source ../test_six_leg/test04.usd]
    # -> sim_isaaclab/usd/six_leg.usda (not in git)

The file only references the robot prim /test04 of the source scene (sim_isaac/make_scene.py's
default source) with its ROS graph switched off, so Isaac Lab and scene_gate.usda simulate one and
the same model: test04.usd is robot/'s URDF (the same links, joints and meshes) imported by
test_six_leg/build_test04_usd.py, with round wheel colliders (spheres of 53 mm: the wheel STL's
convex hull has a bump from the hub motor's cable) and the articulation's solver iterations 32 / 1.
The rest of the source scene (ground, physics scene, lights) stays out; the environment sets its
own to match (six_leg_lab/env_cfg.py, ARCHITECTURE 12, 2026-11-24). Masses added in the URDF by
hand since test04 was imported (robot_config.urdf_added_masses: each limb's DC-DC for now) are
written over the links', as sim_isaac/make_scene.py does.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from six_leg_lab import robot_config as rc  # noqa: E402

TEMPLATE = '''#usda 1.0
(
    defaultPrim = "{prim}"
    metersPerUnit = 1
    upAxis = "Z"
    doc = "Written by sim_isaaclab/scripts/make_usd.py: the robot prim of {source}, its ROS graph off"
)

def Xform "{prim}" (
    prepend references = @{source}@</{prim}>
)
{{
    over "Graph" (
        active = false
    )
    {{
    }}
{masses}}}
'''
MASS = '''
    over "{link}"
    {{
        float physics:mass = {mass!r}
    }}
'''


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--source', default=rc.SOURCE_USD, help='scene whose robot to use (default: %(default)s)')
    ap.add_argument('--prim', default=rc.SOURCE_PRIM)
    args = ap.parse_args()
    source = os.path.abspath(args.source)
    if not os.path.exists(source):
        raise SystemExit(f'{source} does not exist')
    os.makedirs(rc.USD_DIR, exist_ok=True)
    added = rc.urdf_added_masses()
    masses = ''.join(MASS.format(link=link, mass=mass) for link, mass in added.items())
    with open(rc.USD_PATH, 'w') as f:
        f.write(TEMPLATE.format(prim=args.prim, source=source, masses=masses))
    print(f'wrote {rc.USD_PATH}: {source}</{args.prim}>'
          + (f'; masses from the URDF: ' + ', '.join(f'{k} {v:.3f} kg' for k, v in added.items()) if added else ''))


if __name__ == '__main__':
    main()
