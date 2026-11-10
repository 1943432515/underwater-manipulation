"""Evaluate transit, perception, base hold, physical grasp and release together."""
import argparse
import json
from pathlib import Path


def assess(root):
    transit = json.loads((root / 'transit.json').read_text())
    config = json.loads((root / 'configuration.json').read_text())
    run_dir = root / config.get('manipulation_dir', 'physical_trial18')
    run_path = run_dir / 'run.json'
    run = json.loads(run_path.read_text()) if run_path.exists() else {}
    release_path = run_dir / 'release_accuracy.json'
    release = json.loads(release_path.read_text()) if release_path.exists() else {}
    camera_path = run_dir / 'camera_accuracy.json'
    camera = json.loads(camera_path.read_text()) if camera_path.exists() else {}
    trace_path = root / 'vehicle_hold_trace.jsonl'
    trace = [json.loads(line) for line in trace_path.read_text().splitlines()] if trace_path.exists() else []
    phases = {row['phase_at_receipt'] for row in trace}
    mission = [row for row in trace if row['phase_at_receipt'] != 'startup_or_transit']
    legs = transit['legs']
    transit_pass = (transit['status'] == 'completed' and [leg['label'] for leg in legs] == ['staging', 'worksite']
                    and all(leg['hold_sim_s'] >= 2 and leg['max_hold_error_m'] <= .015
                            and leg['max_hold_orientation_error_deg'] <= 5 for leg in legs))
    max_position = max((row['position_error_m'] for row in mission), default=None)
    max_attitude = max((row['attitude_error_deg'] for row in mission), default=None)
    gaps = [(b['receipt_sim_ns'] - a['receipt_sim_ns']) / 1e9 for a, b in zip(mission, mission[1:])]
    max_gap = max(gaps, default=None)
    hold_coverage = {'approach_started', 'visual_lock_acquired', 'payload_scene_added', 'released'} <= phases
    hold_pass = bool(hold_coverage and max_gap is not None and max_gap <= .35
                     and max_position <= .015 and max_attitude <= 5)
    camera_pass = (camera.get('by_phase', {}).get('approach_started', {}).get('samples', 0) > 0
                   and 'visual_lock_acquired' in phases)
    release_pass = release.get('release_accuracy_pass', False)
    return {'integrated_pass': bool(transit_pass and hold_pass and camera_pass and release_pass),
            'transit_pass': transit_pass, 'worksite_hold_pass': hold_pass, 'camera_and_lock_observed': camera_pass,
            'release_accuracy_pass': release_pass, 'manipulation_status': run.get('status', 'missing'),
            'target_world_xyz': run.get('target_world_xyz'),
            'hold': {'samples': len(mission), 'coverage_ok': hold_coverage, 'max_position_error_m': max_position,
                     'max_attitude_error_deg': max_attitude, 'max_sample_gap_sim_s': max_gap, 'observed_phases': sorted(phases)},
            'release': release, 'camera': camera,
            'note': 'Vehicle truth and command are paired by receipt freshness. The separate release check uses a two-wall-second window.'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    print(json.dumps(assess(args.root), indent=2))
