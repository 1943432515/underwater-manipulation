"""Summarize independent telemetry from a physical handoff trial."""
import argparse
import json
import math
from pathlib import Path


def bilateral(row):
    fingers = set()
    for contact in row['contacts']:
        names = [contact['collision1'], contact['collision2']]
        if any(name.split('::')[0] == 'carry_sphere_test' for name in names):
            for finger in ('rs1_130_link', 'rs1_139_link'):
                if any(name.split('::')[0] == 'bluerov2' and finger in name for name in names):
                    fingers.add(finger)
    return len(fingers) == 2


def analyze(root):
    run = json.loads((root / 'run.json').read_text())
    origin = run['target_world_xyz']
    max_approach_displacement = 0.0
    approach_samples = 0
    approach_contact_messages = 0
    transport_stamps = []
    transport_samples = 0
    phase_events = []
    attached_events = 0
    with (root / 'contacts/trace.jsonl').open() as trace:
        for line in trace:
            row = json.loads(line)
            if row['kind'] == 'phase':
                phase_events.append(row['value'])
            elif row['kind'] == 'grasp_state' and row['state'] == 'attached':
                attached_events += 1
            elif row['phase'] in ('approach_started', 'visual_lock_acquired'):
                if row['kind'] == 'target':
                    approach_samples += 1
                    max_approach_displacement = max(max_approach_displacement, math.dist(origin, row['xyz']))
                elif row['kind'] == 'contacts' and row['contacts']:
                    approach_contact_messages += 1
            elif row['phase'] == 'payload_scene_added' and row['kind'] == 'contacts':
                transport_samples += 1
                if bilateral(row):
                    transport_stamps.append(row['source_stamp_ns'])
    stamps = sorted(set(transport_stamps))
    result = {
        'revision': run['revision'],
        'workflow_status': run['status'],
        'observed_phases': phase_events,
        'approach_truth_samples': approach_samples,
        'max_approach_target_displacement_m': max_approach_displacement if approach_samples else None,
        'approach_contact_messages': approach_contact_messages,
        'transport_contact_samples': transport_samples,
        'transport_bilateral_unique_stamps': len(stamps),
        'transport_bilateral_span_sim_s': (stamps[-1] - stamps[0]) / 1e9 if stamps else None,
        'transport_bilateral_max_gap_sim_s': max((b-a for a, b in zip(stamps, stamps[1:])), default=0) / 1e9 if stamps else None,
        'gazebo_attached_events': attached_events,
        'note': 'Phase windows use recorder receipt ordering. These passive observations can miss messages and do not authorize task motion.',
    }
    if (root / 'truth.json').exists():
        truth = json.loads((root / 'truth.json').read_text())
        samples = truth['samples']
        if samples:
            result['first_release_error_m'] = samples[0]['error_to_command_m']
            result['last_release_error_m'] = samples[-1]['error_to_command_m']
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial', type=Path)
    args = parser.parse_args()
    result = analyze(args.trial)
    print(json.dumps(result, indent=2))
