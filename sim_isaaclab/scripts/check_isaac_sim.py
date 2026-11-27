"""Check that Isaac Sim's own Python packages are all still there; print how to put back any that are not.

    python3 sim_isaaclab/scripts/check_isaac_sim.py [--isaac-sim ~/Desktop/isaac_sim_5.1]

Why: the isaaclab conda environment has Isaac Sim's pip_prebundle folders on its PYTHONPATH, ahead
of its own site-packages. A `pip install` there that changes a package's version (numpy, torch,
packaging, ...) uninstalls the copy pip finds first, which is Isaac Sim's, and installs the new one
into the conda environment: Isaac Sim itself then runs without it (2026-11-24: no numpy, so the
ScriptNode extension and with it scene_gate.usda's step gate did not load). Run this after every
pip install in that environment.

A package counts as bundled when the prebundle's packages_list.txt lists it and its PIP-LICENSES.txt
(written when the bundle was made, never touched by pip) has its license; some listed packages
were never bundled.
"""
import argparse
import glob
import os
import re
import sys


def norm(name):
    return re.sub(r'[-_.]+', '_', name).lower()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--isaac-sim', default=os.path.expanduser('~/Desktop/isaac_sim_5.1'))
    root = ap.parse_args().isaac_sim
    missing = []
    for lst in sorted(glob.glob(os.path.join(root, '**', 'pip_prebundle*', 'packages_list.txt'), recursive=True)):
        folder = os.path.dirname(lst)
        lic_path = os.path.join(folder, 'PIP-LICENSES.txt')
        licenses = open(lic_path, errors='ignore').read().lower() if os.path.exists(lic_path) else ''
        present = {}
        for info in glob.glob(os.path.join(folder, '*.dist-info')):
            m = re.match(r'(.+?)-(\d[^-]*)\.dist-info$', os.path.basename(info))
            if m:
                present[norm(m.group(1))] = m.group(2)
        for line in open(lst):
            m = re.match(r'(.+?)-(\d.*)$', line.strip())
            if not m:
                continue
            name, version = m.group(1), m.group(2)
            bundled = re.search(r'(^|\n)[-=#* ]*' + re.escape(name.lower()) + r'[ -]', licenses)
            if bundled and norm(name) not in present:
                missing.append((folder, name, version))
    if not missing:
        print(f'{root}: every bundled package is there')
        return 0
    print(f'{root}: {len(missing)} bundled packages are missing. To put them back (Isaac Sim\'s own pip, no dependencies):')
    for folder, name, version in missing:
        index = ' --index-url https://download.pytorch.org/whl/cu128' if '+cu' in version else ''
        print(f'  {root}/python.sh -m pip install --no-deps --target {folder} {name}=={version}{index}')
    return 1


if __name__ == '__main__':
    sys.exit(main())
