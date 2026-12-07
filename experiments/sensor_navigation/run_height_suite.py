#!/usr/bin/env python3
"""Run a frozen low-beam protocol in an existing isolated ROS/MuJoCo container."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import shutil
import subprocess


def source_commit(root):
    if shutil.which('git'):
        return subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=root, text=True).strip()
    head = (root / '.git/HEAD').read_text().strip()
    if not head.startswith('ref: '):
        return head
    reference = head[5:]
    path = root / '.git' / reference
    if path.exists():
        return path.read_text().strip()
    for line in (root / '.git/packed-refs').read_text().splitlines():
        if line.endswith(' ' + reference):
            return line.split()[0]
    raise ValueError('Cannot determine source commit')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--container')
    parser.add_argument('--inside', action='store_true', help='Run inside the experiment container; supports docker exec -d')
    parser.add_argument('--mapping', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--protocol', type=Path, default=Path(__file__).with_name('low_beam_protocol.json'))
    parser.add_argument('--jobs', type=int, default=2)
    parser.add_argument('--domain', type=int, default=190)
    args = parser.parse_args()
    if not args.inside and not args.container:
        parser.error('--container is required outside the container')
    root = Path(__file__).resolve().parents[2]
    mapping = args.mapping.resolve()
    output = args.output.resolve()
    protocol = json.loads(args.protocol.read_text())
    if not 1 <= args.jobs <= 3 or not 0 <= args.domain <= 232 - 3 * int(protocol['repeats']):
        raise ValueError('Invalid concurrency or domain range')
    manifest = json.loads((mapping / 'world_manifest.json').read_text())
    for field, expected in [('beam_clearance', protocol['beam_clearance_m']),
                            ('nominal_leg_height', protocol['nominal_leg_height_m'])]:
        if abs(manifest[field] - expected) > 1e-6:
            raise ValueError(f'Map geometry mismatch: {field}; rebuild mapping for changed geometry')
    docker_mapping = '/repo/' + str(mapping.relative_to(root))
    docker_output = '/repo/' + str(output.relative_to(root))
    output.mkdir(parents=True, exist_ok=False)
    frozen = dict(protocol=protocol, mapping=str(mapping),
                  map_sha256=hashlib.sha256((mapping / 'map.db').read_bytes()).hexdigest(),
                  base_commit=source_commit(root),
                  truth_usage='Only simulator sensor generation and offline assessment/replay')
    sources = ['run_pipeline.py', 'navigation_stack.py', 'simulator_dynamics.py',
               'scene.py', 'analyze_height_suite.py', 'run_height_suite.py']
    (output / 'code').mkdir()
    frozen['source_sha256'] = {}
    for name in sources:
        source = Path(__file__).parent / name
        shutil.copy2(source, output / 'code' / name)
        frozen['source_sha256'][name] = hashlib.sha256(source.read_bytes()).hexdigest()
    frozen['planner_binary_sha256'] = hashlib.sha256(
        (root / 'install/sensor_navigation/haven_planner/lib/haven_planner/haven_planner_node').read_bytes()).hexdigest()
    frozen['controller_binary_sha256'] = hashlib.sha256(
        (root / 'install/sensor_navigation/haven_planner/lib/haven_planner/closed_loop_controller').read_bytes()).hexdigest()
    (output / 'protocol.json').write_text(json.dumps(frozen, indent=2, ensure_ascii=False))
    tasks = [(policy, rep) for rep in range(1, int(protocol['repeats']) + 1)
             for policy in protocol['policies']]

    def run(item):
        index, (policy, repeat) = item
        name = f'{policy}_{repeat}'
        command = ['python3', 'experiments/sensor_navigation/run_pipeline.py',
                   '--execution-model', 'dynamics', '--stop-policy', 'native',
                   '--phase', 'localization', '--output', docker_output + '/' + name,
                   '--database', docker_mapping + '/map.db',
                   '--goal', docker_mapping + '/recorded_goal.json', '--navigate', '--record',
                   '--height-policy', policy, '--fixed-leg-height', str(protocol['fixed_low_leg_height_m']),
                   '--fixed-height-band', str(protocol['fixed_height_tracking_band_m']),
                   '--duration', str(protocol['duration_s']), '--rate', str(protocol['rate'])]
        prefix = (['env', f'ROS_DOMAIN_ID={args.domain+index}'] if args.inside else
                  ['docker', 'exec', '-e', f'ROS_DOMAIN_ID={args.domain+index}', args.container])
        invocation = prefix + ['bash', '-c', 'cd /repo; source experiments/sensor_navigation/env.sh; exec "$@"', '_'] + command
        print('START', name, flush=True)
        with (output / (name + '.log')).open('w') as log:
            result = subprocess.run(invocation, stdout=log, stderr=subprocess.STDOUT)
        print('DONE', name, result.returncode, flush=True)
        # run_pipeline returns 1 for a fully recorded navigation timeout too.
        # That is a valid negative trial, distinct from a startup crash.
        recorded = (output / name / 'summary.json').exists() and (output / name / 'simulation/truth.csv').exists()
        return dict(name=name, returncode=result.returncode, recording_valid=recorded, command=invocation)

    with ThreadPoolExecutor(max_workers=args.jobs) as executor:
        results = list(executor.map(run, enumerate(tasks)))
    (output / 'run_status.json').write_text(json.dumps(results, indent=2))
    if any(not r['recording_valid'] for r in results):
        raise SystemExit('Some trials lack complete recordings; all logs retained, inspect run_status.json')


if __name__ == '__main__':
    main()
