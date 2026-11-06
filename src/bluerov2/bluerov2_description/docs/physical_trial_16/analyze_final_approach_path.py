"""Measure simulated final-approach duration and joint travel from recorded feedback."""
import argparse
import json
from pathlib import Path
import re


def analyze(root):
    log = (root / 'mission.txt').read_text()
    planned = re.search(r'\[(\d+\.\d+)\] \[autonomous_pick_place\]: Planning grasp:', log)
    finished = re.search(r'\[(\d+\.\d+)\] \[autonomous_pick_place\]: grasp complete; trajectory points=(\d+)', log)
    if not planned or not finished:
        raise RuntimeError(f'No completed final approach in {root}')
    start_wall, end_wall = float(planned[1]), float(finished[1])
    trace = []
    for line in (root / 'approach/trace.jsonl').open():
        row = json.loads(line)
        if (row['kind'] == 'target' and start_wall <= row['received_wall_unix_s'] <= end_wall
                and row.get('joint_stamp_ns') and row.get('arm_and_jaw_positions')):
            trace.append(row)
    if len(trace) < 2:
        raise RuntimeError(f'No recorded joint coverage in {root}')
    axes = {}
    for axis in 'bcde':
        key = f'bluerov2/alpha5_axis_{axis}'
        values = [row['arm_and_jaw_positions'][key] for row in trace]
        axes[axis] = {'start_rad': values[0], 'end_rad': values[-1], 'excursion_rad': max(values) - min(values),
                      'sampled_travel_rad': sum(abs(b - a) for a, b in zip(values, values[1:]))}
    return {'trial': root.name, 'recorded_samples': len(trace), 'moveit_trajectory_points': int(finished[2]),
            'observed_joint_span_sim_s': (trace[-1]['joint_stamp_ns'] - trace[0]['joint_stamp_ns']) / 1e9,
            'planning_and_execution_wall_s': end_wall - start_wall, 'axis': axes,
            'note': 'Window selected by mission log and recorder receipt times. Span uses joint source stamps.'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trials', type=Path, nargs='+')
    args = parser.parse_args()
    print(json.dumps([analyze(root) for root in args.trials], indent=2))
