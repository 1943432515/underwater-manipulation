"""Keep a completed baseline from passing when configured current lacks delivery proof."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from assess_integrated_trial import assess


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('baseline', type=Path)
args = parser.parse_args()
baseline = args.baseline.resolve()
assert assess(baseline)['integrated_pass'] is True

with TemporaryDirectory() as temporary:
    root = Path(temporary)
    for name in ('transit.json', 'vehicle_hold_trace.jsonl', 'manipulation'):
        (root / name).symlink_to(baseline / name)
    config = json.loads((baseline / 'configuration.json').read_text())
    config['water_current_world_mps'] = [0.0, 0.1, 0.0]
    (root / 'configuration.json').write_text(json.dumps(config))
    missing = assess(root)
    assert missing['current_delivery_pass'] is False and missing['integrated_pass'] is False
    summary = {'requested_world_mps': [0.0, 0.1, 0.0], 'current_delivery_ok': True}
    path = root / 'current_delivery_summary.json'
    path.write_text(json.dumps(summary))
    present = assess(root)
    assert present['current_delivery_pass'] is True and present['integrated_pass'] is True
    summary['requested_world_mps'] = [0.0, 0.05, 0.0]
    path.write_text(json.dumps(summary))
    mismatch = assess(root)
    assert mismatch['current_delivery_pass'] is False and mismatch['integrated_pass'] is False
print('PASS: current delivery is required, matched, and leaves zero-current baseline unchanged')
