"""Compare URDF kinematics with pregrasp and grasp feedback from a real run."""
import argparse
import json
from pathlib import Path
import re

import numpy as np

from alpha5_fk import Alpha5Chain


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--urdf', type=Path, required=True)
parser.add_argument('--trial', type=Path, required=True)
args = parser.parse_args()
chain = Alpha5Chain(args.urdf)
log = (args.trial / 'manipulation/mission.txt').read_text()
trace = args.trial / 'manipulation/contacts/trace.jsonl'
targets = {}
pattern = re.compile(r'Planning (pregrasp|grasp(?:_alignment_\d+)?): '
                     r'bluerov2/alpha5_contact_center -> \(([^)]+)\)')
for label, numbers in pattern.findall(log):
    targets[label] = np.fromstring(numbers, sep=',')
feedback = {}
for line in trace.open():
    row = json.loads(line)
    if row['kind'] == 'target' and row['phase'] in ('visual_lock_acquired', 'closing'):
        feedback.setdefault(row['phase'], chain.angles_from_feedback(row['joints']))
for phase, plan in (('visual_lock_acquired', 'pregrasp'),
                    ('closing', next(label for label in reversed(targets) if label.startswith('grasp')))):
    actual = chain.position(feedback[phase])
    error = np.linalg.norm(actual - targets[plan])
    print(phase, plan, 'FK=', actual.round(5).tolist(),
          'planned=', targets[plan].round(5).tolist(), 'difference_m=', round(float(error), 6))
    assert error < .015, (phase, error)
print('PASS: rendered URDF FK agrees with real pregrasp and grasp feedback within 15 mm')
