"""Keep the current trial separate from the matched zero-current baseline."""
import argparse
from pathlib import Path

from summarize_integrated_batch import summarize


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('baseline', type=Path)
parser.add_argument('current_trial', type=Path)
args = parser.parse_args()
result = summarize([args.baseline, args.current_trial])
assert result['attempts'] == 2 and result['integrated_passes'] == 2
assert len(result['profiles']) == 2
velocities = {tuple(profile['configuration']['water_current_world_mps'])
              for profile in result['profiles']}
assert velocities == {(0.0, 0.0, 0.0), (0.0, 0.1, 0.0)}, velocities
print('PASS: 0.1 m/s current and zero-current baseline are separate profiles')
