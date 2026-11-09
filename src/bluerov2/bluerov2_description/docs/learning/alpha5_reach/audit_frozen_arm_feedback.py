"""Audit sampled arm joint feedback against rendered URDF limits.

Contact-trace target rows are sampled feedback, not controller setpoints or a
continuous trajectory. Thus passing this check does not prove collision freedom.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from alpha5_fk import Alpha5Chain


def audit(trial, chain):
    trace = trial / 'manipulation/contacts/trace.jsonl'
    previous_stamp = None
    first_stamp = None
    last_stamp = None
    min_q = np.full(4, np.inf)
    max_q = np.full(4, -np.inf)
    largest_lower_violation = np.zeros(4)
    largest_upper_violation = np.zeros(4)
    phases = {}
    count = 0
    nonmonotonic_stamps = 0
    missing_joints = 0
    for line in trace.open():
        row = json.loads(line)
        if row.get('kind') != 'target':
            continue
        count += 1
        stamp = row['source_stamp_ns']
        first_stamp = stamp if first_stamp is None else first_stamp
        last_stamp = stamp
        nonmonotonic_stamps += previous_stamp is not None and stamp <= previous_stamp
        previous_stamp = stamp
        phases[row.get('phase', 'missing')] = phases.get(row.get('phase', 'missing'), 0) + 1
        try:
            q = chain.angles_from_feedback(row['joints'])
        except KeyError:
            missing_joints += 1
            continue
        min_q = np.minimum(min_q, q)
        max_q = np.maximum(max_q, q)
        largest_lower_violation = np.maximum(largest_lower_violation, chain.limits[:, 0] - q)
        largest_upper_violation = np.maximum(largest_upper_violation, q - chain.limits[:, 1])
    return {
        'trial': trial.name,
        'trace': str(trace),
        'target_feedback_samples': count,
        'sim_time_first_s': first_stamp / 1e9,
        'sim_time_last_s': last_stamp / 1e9,
        'nonmonotonic_or_duplicate_stamps': nonmonotonic_stamps,
        'missing_chain_joints': missing_joints,
        'phase_sample_counts': phases,
        'joints': {
            name: {'urdf_lower_rad': float(chain.limits[j, 0]),
                   'urdf_upper_rad': float(chain.limits[j, 1]),
                   'observed_min_rad': float(min_q[j]),
                   'observed_max_rad': float(max_q[j]),
                   'largest_lower_violation_rad': float(largest_lower_violation[j]),
                   'largest_upper_violation_rad': float(largest_upper_violation[j])}
            for j, name in enumerate(chain.names)},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, required=True)
    parser.add_argument('--trials', nargs='+', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    chain = Alpha5Chain(args.urdf)
    result = {
        'scope': 'sampled joint position feedback only; no continuous-path or collision certification',
        'source_urdf': args.urdf.name,
        'trials': [audit(trial, chain) for trial in args.trials],
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    for trial in result['trials']:
        max_violation = max(max(j['largest_lower_violation_rad'], j['largest_upper_violation_rad'])
                            for j in trial['joints'].values())
        print(trial['trial'], 'samples', trial['target_feedback_samples'],
              'max position limit violation (rad)', max_violation,
              'nonmonotonic stamps', trial['nonmonotonic_or_duplicate_stamps'])


if __name__ == '__main__':
    main()
