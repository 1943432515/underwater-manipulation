import json
import math
from pathlib import Path
import statistics
import sys
from bisect import bisect_left
from types import SimpleNamespace as NS

source = Path('/home/qx012/underwater_ws/src/bluerov2/bluerov2_description/scripts')
sys.path.insert(0, str(source))
from contact_confirmation import BilateralContactConfirmation

root = Path(sys.argv[1])
with (root / 'trace.jsonl').open() as stream:
    rows = [json.loads(line) for line in stream]
targets = sorted((v['source_stamp_ns'], v['xyz']) for v in rows if v['kind'] == 'target')
stamps = [stamp for stamp, _ in targets]
gate = BilateralContactConfirmation('carry_sphere_test', ['bluerov2/alpha5_rs1_130_link', 'bluerov2/alpha5_rs1_139_link'])
errors = []
residuals = []
candidates = 0
for row in rows:
    if row['kind'] != 'contacts' or row['phase'] != '0.185_closing' or len(row['contacts']) < 2:
        continue
    idx = bisect_left(stamps, row['source_stamp_ns'])
    nearby = targets[max(0, idx - 1):idx + 1]
    stamp, target = min(nearby, key=lambda v: abs(v[0] - row['source_stamp_ns']))
    if abs(stamp - row['source_stamp_ns']) > 20_000_000:
        continue
    candidates += 1
    contacts = [NS(collision1=NS(name=c['collision1']), collision2=NS(name=c['collision2']),
                   positions=[NS(x=x, y=y, z=z) for x,y,z in c['positions']],
                   normals=[NS(x=x, y=y, z=z) for x,y,z in c['normals']]) for c in row['contacts']]
    estimate = gate.estimate_sphere_center(contacts, .015)
    if estimate:
        residual, center = estimate
        errors.append(math.dist(center, target))
        residuals.append(residual)
result = {'candidate_samples': candidates, 'accepted_samples': len(errors),
          'median_error_m': statistics.median(errors), 'max_error_m': max(errors),
          'median_agreement_residual_m': statistics.median(residuals),
          'note': 'Fixture contact points in world coordinates, nearest recorded target truth within 20 ms simulated time.'}
print(json.dumps(result, indent=2))
assert len(errors) > 100 and statistics.median(errors) < .001
