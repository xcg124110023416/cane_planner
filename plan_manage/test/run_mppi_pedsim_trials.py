#!/usr/bin/env python3
"""Collect a paired Planner 3 calibration batch using fresh, private pedsim rounds."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

from roslib.packages import find_node
from plan_manage.msg import MppiReplayInput

def record_build(directory):
    node = Path(find_node('plan_manage','kin_replan_node')[0]).resolve()
    libs = subprocess.check_output(['ldd', str(node)], text=True).splitlines()
    files = [node, Path(__file__).resolve().parents[1]/'config/pedsim/blank_scenarios.yaml']
    for name in ('libpath_searching.so','libconvex_corridor.so'):
        files.append(Path(next(line for line in libs if line.strip().startswith(name+' ')).split('=>')[1].split()[0]))
    fingerprints = {file.name: hashlib.sha256(file.read_bytes()).hexdigest() for file in files}
    fingerprints['MppiReplayInput_md5'] = MppiReplayInput._md5sum
    (directory/'build.json').write_text(json.dumps(fingerprints, indent=2)+'\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--seeds', type=int, nargs='+', default=[0, 1])
    args = parser.parse_args()
    if len(set(args.seeds)) != len(args.seeds) or any(not 0<=seed<=2147483647 for seed in args.seeds):
        parser.error('seeds must be distinct nonnegative ROS integers')
    args.directory.mkdir(parents=True, exist_ok=False)
    record_build(args.directory)
    cases = []
    for scenario in ('headon', 'crossing'):
        cases.append((scenario, 0, False, True, .25, True))
    for seed_index, seed in enumerate(args.seeds):
        for scene_index, scenario in enumerate(('headon', 'crossing', 'crowd_2')):
            cells = [(False, False), (True, False), (False, True), (True, True)]
            shift = (seed_index + scene_index) % len(cells)
            for margin, passing in cells[shift:]+cells[:shift]:
                cases.append((scenario, seed, margin, passing, .25, False))
            if scenario == 'crossing':
                cases.append((scenario, seed, True, False, .35, False))
    manifest = []
    for scenario, seed, margin, passing, comfort, capture in cases:
        name = ('capture_' if capture else '')+f'{scenario}_s{seed}_m{int(margin)}p{int(passing)}_d{comfort:.2f}'
        command = [sys.executable, str(Path(__file__).with_name('pedsim_navigation_smoke.py')),
                   scenario, '--pedestrian-mode', 'independent', '--mpc-seed', str(seed),
                   '--corridor-comfort', str(comfort), '--trial-dir', str(args.directory/name)]
        if margin: command.append('--margin-cost')
        if passing: command.append('--passing-mode')
        if capture: command.append('--capture-input')
        print(name, flush=True)
        with (args.directory/(name+'.log')).open('x') as log:
            result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
        manifest.append(dict(name=name, scenario=scenario, seed=seed, margin=margin, passing=passing,
                             comfort=comfort, comfort_parameter="d_corridor_comfort",
                             capture=capture, exit_code=result.returncode))
        (args.directory/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
        if result.returncode: print('Failed:', name, flush=True)
    sys.exit(any(row['exit_code'] for row in manifest))


if __name__ == '__main__':
    main()
