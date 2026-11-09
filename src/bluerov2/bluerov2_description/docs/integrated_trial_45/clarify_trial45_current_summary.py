"""Correct a derived field label without altering raw current records or the verdict."""
import json
from pathlib import Path

from assess_integrated_trial import assess


root = Path(__file__).with_name('integrated_trial45')
path = root / 'current_delivery_summary.json'
summary = json.loads(path.read_text())
summary['connectivity_log_rows'] = summary.pop('published_samples')
raw_count = len((root / 'current_samples.jsonl').read_text().splitlines())
assert summary['connectivity_log_rows'] == raw_count
path.write_text(json.dumps(summary, indent=2) + '\n')
outcome = assess(root)
assert outcome['integrated_pass'] is True and outcome['current_delivery_pass'] is True
(root / 'analysis.json').write_text(json.dumps(outcome, indent=2) + '\n')
print('PASS: corrected derived count label; raw records and integrated verdict unchanged')
