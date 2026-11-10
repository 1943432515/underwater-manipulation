"""Summarize independent telemetry from a physical handoff trial."""
import argparse
import json
import math
from pathlib import Path
import statistics


def finger_contacts(row):
    fingers = {}
    for contact in row['contacts']:
        names = [contact['collision1'], contact['collision2']]
        if any(name.split('::')[0] == 'carry_sphere_test' for name in names):
            for finger in ('rs1_130_link', 'rs1_139_link'):
                if any(name.split('::')[0] == 'bluerov2' and finger in name for name in names):
                    fingers.setdefault(finger, []).extend(contact['positions'])
    return fingers


def analyze(root):
    run = json.loads((root / 'run.json').read_text())
    origin = run['target_world_xyz']
    max_approach_displacement = 0.0
    approach_samples = 0
    approach_contact_messages = 0
    transport_stamps = []
    transport_samples = 0
    transport_first_xyz = None
    transport_last_xyz = None
    transport_target_stamps = []
    midpoint_errors = []
    contact_spans = []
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
                fingers = finger_contacts(row)
                if len(fingers) == 2:
                    transport_stamps.append(row['source_stamp_ns'])
                    if row['target_xyz'] is not None and all(fingers.values()):
                        points = [tuple(statistics.mean(axis) for axis in zip(*side))
                                  for side in fingers.values()]
                        midpoint = tuple((a + b) / 2 for a, b in zip(*points))
                        midpoint_errors.append(math.dist(midpoint, row['target_xyz']))
                        contact_spans.append(math.dist(*points))
            elif row['phase'] == 'payload_scene_added' and row['kind'] == 'target':
                transport_target_stamps.append(row['source_stamp_ns'])
                if transport_first_xyz is None:
                    transport_first_xyz = row['xyz']
                transport_last_xyz = row['xyz']
    stamps = sorted(set(transport_stamps))
    coverage = None
    if stamps and transport_target_stamps:
        target_start, target_end = min(transport_target_stamps), max(transport_target_stamps)
        coverage = {
            'target_stamp_span_sim_s': (target_end - target_start) / 1e9,
            'start_uncovered_sim_s': max(0, stamps[0] - target_start) / 1e9,
            'end_uncovered_sim_s': max(0, target_end - stamps[-1]) / 1e9,
            'note': 'Window endpoints come from stamped target samples classified by recorder receipt phase.',
        }
    result = {
        'revision': run['revision'],
        'workflow_status': run['status'],
        'observed_phases': phase_events,
        'approach_truth_samples': approach_samples,
        'max_approach_target_displacement_m': max_approach_displacement if approach_samples else None,
        'approach_contact_messages': approach_contact_messages,
        'transport_contact_samples': transport_samples,
        'transport_target_displacement_m': (math.dist(transport_first_xyz, transport_last_xyz)
                                             if transport_first_xyz is not None else None),
        'transport_bilateral_unique_stamps': len(stamps),
        'transport_bilateral_span_sim_s': (stamps[-1] - stamps[0]) / 1e9 if stamps else None,
        'transport_bilateral_max_gap_sim_s': max((b-a for a, b in zip(stamps, stamps[1:])), default=0) / 1e9 if stamps else None,
        'transport_bilateral_target_window': coverage,
        'gazebo_attached_events': attached_events,
        'contact_midpoint_replay': ({
            'samples': len(midpoint_errors),
            'median_world_error_m': statistics.median(midpoint_errors),
            'max_world_error_m': max(midpoint_errors),
            'median_contact_span_m': statistics.median(contact_spans),
            'note': 'Diagnostic midpoint compared to latest received target truth. Contact and truth times are not synchronized.',
        } if midpoint_errors else None),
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
