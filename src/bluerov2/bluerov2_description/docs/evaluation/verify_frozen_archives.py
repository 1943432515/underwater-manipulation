"""Verify archived bytes and frozen-profile grouping in both workspace copies."""
import hashlib
import json
from pathlib import Path
import argparse
import zipfile

from summarize_frozen_conditions import summarize


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('docs_roots', nargs='+', type=Path)
parser.add_argument('--trials', nargs='+', type=int, default=(46, 47, 48))
args = parser.parse_args()
by_copy = []
for root in args.docs_roots:
    paths = [root / f'integrated_trial_{number}' for number in args.trials]
    for path in paths:
        hashes = json.loads((path / 'hashes.json').read_text())
        actual = {str(item.relative_to(path)): hashlib.sha256(item.read_bytes()).hexdigest()
                  for item in path.rglob('*') if item.is_file() and item.name != 'hashes.json'}
        assert hashes == actual, path
        for archive in path.glob('*.zip'):
            with zipfile.ZipFile(archive) as content:
                assert content.testzip() is None, archive
        assert json.loads((path / 'analysis.json').read_text())['integrated_pass'] is True
        assert (path / 'frozen_inputs_postrun_check.log').read_text().strip() == 'PASS: frozen executable inputs match'
    grouped = summarize(paths)
    assert grouped['attempts'] == grouped['passes'] == len(args.trials), grouped
    assert grouped['exact_profile_groups'] == 1 and grouped['repeated_exact_profiles'] == 1, grouped
    by_copy.append([{str(item.relative_to(path)): hashlib.sha256(item.read_bytes()).hexdigest()
                     for item in path.rglob('*') if item.is_file()} for path in paths])
assert all(copy == by_copy[0] for copy in by_copy[1:]), 'Archive copies differ'
print(f'PASS: {len(args.trials)} archives complete, ZIP CRCs and SHA-256 match '
      f'{len(by_copy)} copies; one frozen profile has {grouped["passes"]}/{grouped["attempts"]} passes')
