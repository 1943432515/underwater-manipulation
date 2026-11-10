"""Compare correction slip and controller tracking in the matched replay."""
import argparse
from bisect import bisect_right
import json
import math
from pathlib import Path
import statistics

from analyze_physical_handoff import finger_contacts
from summarize_placement_slip_fixture import summarize


def positions_at(points, times, time_ns):
    index = bisect_right(times, time_ns)
    if index == 0:
        return points[0][1]
    if index == len(points):
        return points[-1][1]
    before, after = points[index - 1], points[index]
    fraction = (time_ns - before[0]) / (after[0] - before[0])
    return [a + fraction * (b - a) for a, b in zip(before[1], after[1])]


def normal_opposition(contacts):
    normals = {}
    for contact in contacts:
        pair = (contact['collision1'], contact['collision2'])
        if not any(name.startswith('carry_sphere_test::') for name in pair):
            continue
        for finger in ('rs1_130_link', 'rs1_139_link'):
            if any(name.startswith('bluerov2::') and finger in name for name in pair):
                normals.setdefault(finger, []).extend(contact['normals'])
    if len(normals) != 2 or not all(normals.values()):
        return None
    a, b = (tuple(statistics.mean(axis) for axis in zip(*samples)) for samples in normals.values())
    length = math.hypot(*a) * math.hypot(*b)
    return -sum(x * y for x, y in zip(a, b)) / length if length else None


def analyze(root):
    result = summarize(root)
    state = json.loads((root / 'summary.json').read_text())
    reference = json.loads((root / 'waypoints.json').read_text())
    names = state['joint_names']
    start, end = reference[0][1], reference[-1][1]
    duration = reference[-1][0]
    straight = [(0, start), (duration, end)]
    reference_times = [ns for ns, _ in reference]
    endpoint_difference = max(math.dist(positions, positions_at(straight, [0, duration], ns))
                              for ns, positions in reference)
    result.update(source_waypoints=len(reference), source_duration_sim_s=duration / 1e9,
                  source_max_gap_sim_s=state['source_max_gap_sim_s'],
                  source_vs_straight_max_joint_distance_rad=endpoint_difference)
    motion_rows = {f"{row['fixture']}_motion": [] for row in state['fixtures']}
    transport_stamps = {f"{row['fixture']}_transport": set() for row in state['fixtures']}
    start_stamps = {row['fixture']: row['before_motion']['stamp_sim_ns'] for row in state['fixtures']
                    if 'before_motion' in row}
    start_opposition = {index: [] for index in start_stamps}
    for line in (root / 'trace.jsonl').open():
        row = json.loads(line)
        if row['phase'] in motion_rows and row['kind'] in ('motion_command', 'joint_feedback'):
            motion_rows[row['phase']].append(row)
        if row['phase'] in transport_stamps and row['kind'] == 'contacts' and len(finger_contacts(row)) == 2:
            transport_stamps[row['phase']].add(row['source_stamp_ns'])
        if row['kind'] == 'contacts' and row['phase'].split('_', 1)[0].isdigit():
            index = int(row['phase'].split('_', 1)[0])
            if index in start_stamps and abs(row['source_stamp_ns'] - start_stamps[index]) <= 50_000_000:
                value = normal_opposition(row['contacts'])
                if value is not None:
                    start_opposition[index].append(value)

    for trial, summary in zip(state['fixtures'], result['fixtures']):
        summary['profile'] = trial['profile']
        opposition = start_opposition.get(trial['fixture'])
        if opposition:
            summary['pre_correction_normal_opposition_median'] = statistics.median(opposition)
            summary['pre_correction_normal_opposition_samples'] = len(opposition)
        if 'transport_shift_m' in trial:
            stamps = sorted(transport_stamps[f"{trial['fixture']}_transport"])
            summary.update(transport_shift_mm=trial['transport_shift_m'] * 1000,
                           correction_start_difference_mm=trial['difference_from_original_correction_start_m'] * 1000,
                           bilateral_transport_samples=len(stamps),
                           bilateral_transport_max_gap_sim_s=max((b - a for a, b in zip(stamps, stamps[1:])),
                                                                  default=0) / 1e9 if stamps else None)
        if 'base_error_change_m' in trial:
            summary.update(correction_scale=trial['correction_scale'],
                           goal_error_before_mm=trial['before_motion']['goal_error_m'] * 1000,
                           goal_error_after_mm=trial['after_motion']['goal_error_m'] * 1000,
                           goal_error_change_mm=trial['base_error_change_m'] * 1000)
        rows = motion_rows[f"{trial['fixture']}_motion"]
        command = next((row for row in rows if row['kind'] == 'motion_command'), None)
        if command is None:
            continue
        actual = [(row['source_stamp_ns'] - command['issued_sim_ns'], [row['joints'][name] for name in names])
                  for row in rows if row['kind'] == 'joint_feedback']
        source_errors = [math.dist(positions, positions_at(reference, reference_times, ns))
                         for ns, positions in actual if 0 <= ns <= duration]
        summary['feedback_samples_in_command_window'] = len(source_errors)
        summary['source_path_rms_joint_distance_rad'] = (math.sqrt(sum(v * v for v in source_errors) / len(source_errors))
                                                        if source_errors else None)
        commanded_endpoint = command['waypoints'][-1][1]
        summary['settled_endpoint_joint_distance_rad'] = math.dist(actual[-1][1], commanded_endpoint) if actual else None
    result['tracking_note'] = ('Measured and reference times are aligned at command issuance. '
                               'Transport and controller latency are included in the tracking residual.')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    print(json.dumps(analyze(args.root), indent=2))
