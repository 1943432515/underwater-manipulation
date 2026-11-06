"""Align placement log windows with the passive target and joint trace."""
import argparse
import json
import math
from pathlib import Path
import re


def compare(root):
    timeline = []
    for line in (root / 'approach/trace.jsonl').open():
        row = json.loads(line)
        if row['kind'] == 'target' and row.get('arm_and_jaw_positions'):
            timeline.append(row)

    motions = []
    pending = None
    offset = None
    for line in (root / 'mission.txt').read_text().splitlines():
        event = re.search(r'\[(\d+\.\d+)\] \[autonomous_pick_place\]: (.*)', line)
        if not event:
            continue
        stamp, message = float(event[1]), event[2]
        start = re.match(r'Planning (place(?:_contact_correction)?):', message)
        if start:
            pending = {'label': start[1], 'start_wall_unix_s': stamp, 'start_offset_m': offset}
        elif pending and message.startswith(pending['label'] + ' complete;'):
            pending['end_wall_unix_s'] = stamp
        elif message.startswith('Contact sphere center in '):
            coordinates = re.search(r'\(([^()]+)\)', message)[1]
            offset = [float(v) for v in coordinates.split(',')]
            if pending and 'end_wall_unix_s' in pending:
                pending['end_offset_m'] = offset
                pending['offset_shift_m'] = math.dist(pending['start_offset_m'], offset)
                motions.append(pending)
                pending = None

    for motion in motions:
        rows = [row for row in timeline if motion['start_wall_unix_s'] <= row['received_wall_unix_s']
                <= motion['end_wall_unix_s']]
        motion['samples'] = len(rows)
        if not rows:
            continue
        joint_rows = [row['arm_and_jaw_positions'] for row in rows]
        joint_names = sorted(set.intersection(*(set(row) for row in joint_rows)))
        motion['joint_excursion_rad'] = {
            key: max(row[key] for row in joint_rows) - min(row[key] for row in joint_rows)
            for key in joint_names
        }
        motion['world_target_displacement_m'] = math.dist(rows[0]['xyz'], rows[-1]['xyz'])

    return {'motions': motions, 'note': 'Motion windows use log and recorder wall time. Joint states are '
            'last received at each truth sample. Offset estimates are from the contact feedback log.'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial', type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(args.trial), indent=2))
