"""Validate the Y hold and visual marker fixes with frozen full trials."""

import json
import os
from pathlib import Path
import subprocess
import sys
import time

REVISION = 'b5892c090cc8d9559b77028057785c20eed547c9'
PACKAGE = Path('/home/qx012/underwater_ws_gitlab_snapshot/src/bluerov2/bluerov2_description')
RUNNER = PACKAGE / 'docs/trajectory_recording/run_integrated_with_trajectory_evidence.py'
ROOT = Path('/home/qx012/worksite_fix_validation_20261116')
JOBS = [(name, target, .12, [0.0, .1, 0.0]) for name, target in [
    ('x150_y08_r01', [1.50, 0.08, -1.15]),
    ('x154_y16_r01', [1.54, 0.16, -1.15]),
    ('center_r01', [1.54, 0.12, -1.15]),
    ('x150_y08_r02', [1.50, 0.08, -1.15]),
    ('x154_y16_r02', [1.54, 0.16, -1.15]),
]]


def summarize(name, target, noise, current, output, exit_code, elapsed):
    row = {'name': name, 'target_world_m': target, 'revision': REVISION,
           'camera_noise_stddev': noise, 'water_current_world_mps': current,
           'exit_code': exit_code, 'elapsed_wall_s': elapsed, 'output_dir': str(output)}
    for filename, key in [('analysis.json', 'analysis'),
                          ('visual_worksite.json', 'worksite')]:
        path = output / filename
        if path.exists():
            try:
                row[key] = json.loads(path.read_text())
            except (OSError, json.JSONDecodeError) as error:
                row[f'{key}_read_error'] = str(error)
    row['passed'] = bool(exit_code == 0 and row.get('analysis', {}).get('integrated_pass'))
    if not row['passed']:
        if row.get('worksite', {}).get('status') == 'failed':
            row['failure_stage'] = 'visual_worksite'
        elif 'analysis' in row:
            row['failure_stage'] = 'integrated_assessment'
        else:
            existing = [key for key in ('configuration.json', 'transit.json', 'visual_reset.log',
                        'visual_worksite.log', 'manipulation/run.json') if (output / key).exists()]
            row['failure_stage'] = 'runner_before_assessment'
            row['existing_artifacts'] = existing
    return row


def main():
    ROOT.mkdir(exist_ok=True)
    path = ROOT / 'manifest.json'
    if path.exists():
        manifest = json.loads(path.read_text())
        if manifest['revision'] != REVISION or manifest['jobs'] != [list(job) for job in JOBS]:
            raise RuntimeError('Existing manifest does not match the frozen experiment design')
    else:
        manifest = {'revision': REVISION, 'jobs': JOBS,
                    'design': 'Two repeats at each of two previously problematic corners plus one center regression under simultaneous camera noise 0.12 and world +Y current 0.1 m/s; no replacements',
                    'results': []}
        path.write_text(json.dumps(manifest, indent=2) + '\n')
    completed = {row['name'] for row in manifest['results']}
    for index, (name, target, noise, current) in enumerate(JOBS):
        if name in completed:
            print(f'RUN_ALREADY_RECORDED {name}', flush=True)
            continue
        output = ROOT / name
        if output.exists():
            raise RuntimeError(f'Output exists without a manifest result: {output}')
        domain = 218 + index
        partition = f'worksite_fix_20261116_{name}'
        command = [sys.executable, str(RUNNER), '--output-dir', str(output),
                   '--ros-domain-id', str(domain), '--partition', partition,
                   '--revision', REVISION, '--target-world-xyz', *map(str, target),
                   '--camera-tilt', '0.147', '--grasp-correction-gain', '0.75',
                   '--jaw-open-angle', '0.42', '--package', str(PACKAGE), '--visual-worksite',
                   '--camera-noise-stddev', str(noise), '--water-current-xyz', *map(str, current)]
        env = dict(os.environ)
        print(f'RUN_START {name} target={target} noise={noise} current={current} domain={domain}', flush=True)
        started = time.monotonic()
        with (ROOT / f'{name}.stdout.log').open('w') as log:
            code = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, env=env).returncode
        row = summarize(name, target, noise, current, output, code, time.monotonic() - started)
        manifest['results'].append(row)
        pending = ROOT / 'manifest.json.tmp'
        pending.write_text(json.dumps(manifest, indent=2) + '\n')
        pending.replace(ROOT / 'manifest.json')
        print(f'RUN_END {name} passed={row["passed"]} stage={row.get("failure_stage", "complete")}', flush=True)
    print('FIX_VALIDATION_BATCH_COMPLETE', flush=True)


if __name__ == '__main__':
    main()
