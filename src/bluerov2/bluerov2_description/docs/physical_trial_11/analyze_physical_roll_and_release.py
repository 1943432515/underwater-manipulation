import json
import math
from pathlib import Path
import re
import statistics
import sys

root = Path(sys.argv[1])
log = (root / 'mission.txt').read_text()
def event(label):
    match = re.search(r'\[INFO\] \[([\d.]+)\] \[[^\]]+\]: ' + re.escape(label), log)
    return float(match.group(1)) if match else None

with (root / 'contacts/trace.jsonl').open() as stream:
    targets = [row for line in stream if (row := json.loads(line))['kind'] == 'target']
wrist = [json.loads(line) for line in (root/'wrist_contacts.jsonl').open()]
stages = {
    'final_approach': ('Planning grasp:', 'grasp complete;'),
    'transport': ('Planning place:', 'place complete;'),
    'correction': ('Planning place_contact_correction:', 'place_contact_correction complete;'),
}
result = {'stages': {}}
for stage, labels in stages.items():
    a,b = map(event,labels)
    if a is None or b is None:
        continue
    qs = [row['joints']['bluerov2/alpha5_axis_b'] for row in targets if a <= row['wall_unix_s'] <= b and 'bluerov2/alpha5_axis_b' in row['joints']]
    result['stages'][stage] = {'wall_s':b-a, 'max_abs_roll_rad':max(map(abs,qs),default=None)}
paired = [math.dist(row['center_in_wrist_m'],row['truth_in_wrist_m']) for row in wrist if 'truth_in_wrist_m' in row]
result['wrist_audit'] = {'samples':len(wrist), 'matched_truth':len(paired), 'median_error_m':statistics.median(paired) if paired else None}
release = event('Physical phase: released')
if release is not None:
    truth = json.loads((root/'truth.json').read_text())['samples']
    near = lambda t: min(targets,key=lambda row:abs(row['wall_unix_s']-t))
    first,last = truth[0],truth[-1]
    a,b = [near(release+row['after_detach_wall_s']) for row in (first,last)]
    result['release'] = {
        'first_error_m': first['error_to_command_m'],
        'last_error_m': last['error_to_command_m'],
        'base_frame_displacement_m': math.dist(first['object_in_base_m'],last['object_in_base_m']),
        'approx_world_displacement_m': math.dist(a['xyz'],b['xyz']),
        'approx_world_delta_m': [y-x for x,y in zip(a['xyz'],b['xyz'])],
        'matching_wall_time_differences_s': [abs(row['wall_unix_s']-release-info['after_detach_wall_s']) for row,info in zip((a,b),(first,last))],
        'note':'World samples are nearest recorder receipts to release log plus observer wall interval. The observation begins after release acknowledgement.',
    }
print(json.dumps(result,indent=2))
