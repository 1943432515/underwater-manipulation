"""Evaluate transit, perception, base hold, physical grasp and release together."""
import argparse
import json
import math
from pathlib import Path
import statistics


REQUIRED_PHASES = {'approach_started', 'visual_lock_acquired', 'payload_scene_added', 'released'}


def camera_evidence(run_dir):
    summary = run_dir / 'camera_accuracy.json'
    if summary.exists():
        return json.loads(summary.read_text())
    raw = run_dir / 'camera_accuracy.jsonl'
    if not raw.exists():
        return {}
    by_phase = {}
    for line in raw.read_text().splitlines():
        row = json.loads(line)
        if math.isfinite(row['error_m']):
            by_phase.setdefault(row['phase_at_receipt'], []).append(row['error_m'])
    return {'by_phase': {phase: {'samples': len(values), 'median_error_m': statistics.median(values),
                                 'max_error_m': max(values)} for phase, values in by_phase.items()},
            'summary_source': 'partial raw camera trace after observer interruption'}


def vehicle_mission_samples(trace, contact_trace):
    phases = {row['phase_at_receipt'] for row in trace}
    mission = [row for row in trace if row['phase_at_receipt'] != 'startup_or_transit']
    if REQUIRED_PHASES <= phases or not contact_trace.exists():
        return mission, phases, REQUIRED_PHASES <= phases, 'vehicle phase subscription'
    first_by_phase = {}
    phase_events = set()
    with contact_trace.open() as stream:
        for line in stream:
            row = json.loads(line)
            if row['kind'] == 'phase':
                phase_events.add(row['value'])
            elif row['kind'] == 'target' and row['phase'] in phase_events:
                first_by_phase.setdefault(row['phase'], row['source_stamp_ns'])
    if 'approach_started' not in first_by_phase:
        return mission, phases, False, 'vehicle phase subscription'
    start = first_by_phase['approach_started']
    mission = [row for row in trace if row['receipt_sim_ns'] >= start]
    coverage = bool(mission and REQUIRED_PHASES <= first_by_phase.keys()
                    and all(any(0 <= row['receipt_sim_ns'] - first_by_phase[phase] <= 350_000_000
                                for row in mission) for phase in REQUIRED_PHASES))
    return mission, set(first_by_phase), coverage, 'contact phase events joined to vehicle samples by Gazebo clock'


def assess(root):
    transit = json.loads((root / 'transit.json').read_text())
    config = json.loads((root / 'configuration.json').read_text())
    run_dir = root / config.get('manipulation_dir', 'physical_trial18')
    run_path = run_dir / 'run.json'
    run = json.loads(run_path.read_text()) if run_path.exists() else {}
    release_path = run_dir / 'release_accuracy.json'
    release = json.loads(release_path.read_text()) if release_path.exists() else {}
    requested_current = config.get('water_current_world_mps', (0.0, 0.0, 0.0))
    requested_profile = config.get('water_current_profile', 'constant')
    requested_amplitude = config.get('water_current_amplitude_world_mps', (0.0, 0.0, 0.0))
    current_summary_path = root / 'current_delivery_summary.json'
    current_delivery = (json.loads(current_summary_path.read_text()) if current_summary_path.exists() else None)
    current_delivery_pass = (not any(requested_current) and requested_profile == 'constant' or bool(
        current_delivery and current_delivery.get('current_delivery_ok')
        and list(current_delivery.get('requested_world_mps', ())) == list(requested_current)
        and current_delivery.get('profile', 'constant') == requested_profile
        and list(current_delivery.get('amplitude_world_mps', (0.0, 0.0, 0.0))) == list(requested_amplitude)))
    camera = camera_evidence(run_dir)
    trace_path = root / 'vehicle_hold_trace.jsonl'
    trace = [json.loads(line) for line in trace_path.read_text().splitlines()] if trace_path.exists() else []
    phase_events_path = root / 'vehicle_phase_events.jsonl'
    phase_events = ([json.loads(line)['phase'] for line in phase_events_path.read_text().splitlines()]
                    if phase_events_path.exists() else None)
    mission, phases, hold_coverage, phase_source = vehicle_mission_samples(trace, run_dir / 'contacts/trace.jsonl')
    legs = transit['legs']
    transit_pass = (transit['status'] == 'completed' and [leg['label'] for leg in legs] == ['staging', 'worksite']
                    and all(leg['hold_sim_s'] >= 2 and leg['max_hold_error_m'] <= .015
                            and leg['max_hold_orientation_error_deg'] <= 5 for leg in legs))
    max_position = max((row['position_error_m'] for row in mission), default=None)
    max_attitude = max((row['attitude_error_deg'] for row in mission), default=None)
    gaps = [(b['receipt_sim_ns'] - a['receipt_sim_ns']) / 1e9 for a, b in zip(mission, mission[1:])]
    max_gap = max(gaps, default=None)
    hold_pass = bool(hold_coverage and max_gap is not None and max_gap <= .35
                     and max_position <= .015 and max_attitude <= 5)
    camera_pass = (camera.get('by_phase', {}).get('approach_started', {}).get('samples', 0) > 0
                   and 'visual_lock_acquired' in phases)
    release_pass = release.get('release_accuracy_pass', False)
    marker_error = None
    marker_pass = True
    if config.get('visual_worksite'):
        selection_path = root / 'visual_worksite.json'
        scene_path = run_dir / 'scene_audit.json'
        marker_pass = selection_path.exists() and scene_path.exists()
        if marker_pass:
            selection = json.loads(selection_path.read_text())
            scene = json.loads(scene_path.read_text())
            marker_error = math.dist(scene['mean_xyz_m'], selection['fixed_place_world_m'])
            marker_pass = marker_error <= .006
    return {'integrated_pass': bool(transit_pass and hold_pass and camera_pass and release_pass
                                    and current_delivery_pass and marker_pass),
            'transit_pass': transit_pass, 'worksite_hold_pass': hold_pass, 'camera_and_lock_observed': camera_pass,
            'current_delivery_pass': current_delivery_pass,
            'release_accuracy_pass': release_pass, 'manipulation_status': run.get('status', 'missing'),
            'fixed_world_marker_pass': marker_pass, 'fixed_world_marker_error_m': marker_error,
            'target_world_xyz': run.get('target_world_xyz', config.get('target_world_xyz')),
            'hold': {'samples': len(mission), 'coverage_ok': hold_coverage, 'max_position_error_m': max_position,
                     'max_attitude_error_deg': max_attitude, 'max_sample_gap_sim_s': max_gap,
                     'observed_phases': sorted(phases), 'phase_source': phase_source,
                     'phase_events_observed': sorted(set(phase_events)) if phase_events is not None else None},
            'release': release, 'camera': camera, 'current_delivery': current_delivery,
            'note': 'Vehicle truth and command are paired by receipt freshness. The separate release check uses a two-wall-second window.'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    print(json.dumps(assess(args.root), indent=2))
