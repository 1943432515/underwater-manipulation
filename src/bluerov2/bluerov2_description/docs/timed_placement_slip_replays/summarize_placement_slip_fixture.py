"""Audit bilateral contact and source-time wrist slip for each fixture repeat."""
import argparse
import json
from pathlib import Path

from analyze_physical_handoff import finger_contacts


def summarize(root):
    fixture = json.loads((root / 'summary.json').read_text())
    trial_rows = {row['fixture']: row for row in fixture['fixtures']}
    motion_stamps = {index: set() for index in trial_rows}
    attachment_events = 0
    for line in (root / 'trace.jsonl').open():
        row = json.loads(line)
        if row['kind'] == 'grasp_state' and row['state'] == 'attached':
            attachment_events += 1
        if row['kind'] != 'contacts' or not row['phase'].endswith('_motion'):
            continue
        index = int(row['phase'].split('_', 1)[0])
        trial = trial_rows[index]
        start = trial.get('before_motion', {}).get('stamp_sim_ns')
        end = trial.get('after_motion', {}).get('stamp_sim_ns')
        if start is None or end is None or not start <= row['source_stamp_ns'] <= end:
            continue
        if len(finger_contacts(row)) == 2:
            motion_stamps[index].add(row['source_stamp_ns'])

    results = []
    for index, trial in trial_rows.items():
        stamps = sorted(motion_stamps[index])
        results.append({
            'fixture': index,
            'offset_source_trial': trial['offset_source_trial'],
            'contact_gate_confirmed': trial['contact_gate_confirmed'],
            'stationary_shift_mm': trial['stationary_shift_m'] * 1000 if 'stationary_shift_m' in trial else None,
            'motion_shift_mm': trial['motion_shift_m'] * 1000 if 'motion_shift_m' in trial else None,
            'bilateral_motion_samples': len(stamps),
            'bilateral_motion_span_sim_s': (stamps[-1] - stamps[0]) / 1e9 if stamps else None,
            'bilateral_motion_max_gap_sim_s': max((b - a for a, b in zip(stamps, stamps[1:])), default=0) / 1e9
            if stamps else None,
        })
    return {'status': fixture['status'], 'observed_attachment_events': attachment_events, 'fixtures': results}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    print(json.dumps(summarize(args.root), indent=2))
