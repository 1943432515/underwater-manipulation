"""Measure drift from the final observed jaw contact using target source stamps."""
import argparse
from bisect import bisect_left
import json
import math
from pathlib import Path
import statistics

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('directory', type=Path)
parser.add_argument('--fixture', action='store_true')
args = parser.parse_args()

def jaw_contact(row):
    if row['kind'] != 'contacts':
        return False
    for contact in row['contacts']:
        names = [contact['collision1'],contact['collision2']]
        if any(n.split('::')[0]=='carry_sphere_test' for n in names) and any('rs1_130_link' in n or 'rs1_139_link' in n for n in names):
            return True
    return False

def interpolate(rows, ns, key):
    stamps = [row['source_stamp_ns'] for row in rows]
    idx = bisect_left(stamps, ns)
    if idx < len(stamps) and stamps[idx] == ns:
        return rows[idx][key]
    if idx == 0 or idx == len(stamps):
        return None
    lo,hi = stamps[idx-1:idx+1]
    if hi - lo > 150_000_000:
        return None
    fraction = (ns-lo)/(hi-lo)
    return [a + fraction*(b-a) for a,b in zip(rows[idx-1][key],rows[idx][key])]

def measure(rows, truth, world_key, start, ack):
    contacts = [row['source_stamp_ns'] for row in rows if jaw_contact(row) and row['source_stamp_ns'] >= start - 100_000_000]
    if not contacts:
        return {'status':'no_jaw_contact_near_release'}
    last = max(contacts)
    first = interpolate(truth,last,world_key)
    later = interpolate(truth,last+1_000_000_000,world_key)
    result = {'last_jaw_contact_sim_ns':last, 'contact_after_ramp_start_sim_s':(last-start)/1e9,
              'open_or_ack_after_contact_sim_s':(ack-last)/1e9,
              'status':'measured' if first is not None and later is not None else 'truth_window_incomplete'}
    if first is not None and later is not None:
        result['world_drift_after_1_sim_s_m'] = math.dist(first,later)
        result['world_delta_after_1_sim_s_m'] = [b-a for a,b in zip(first,later)]
    if truth and 'target_in_base_m' in truth[0]:
        for label,ns in (('at_last_contact',last),('after_1_sim_s',last+1_000_000_000)):
            point = interpolate(truth,ns,'target_in_base_m')
            if point is not None:
                result[f'base_error_{label}_m'] = math.dist(point,[.55,.2,-.12])
    return result

if args.fixture:
    root = args.directory
    data = json.loads((root/'summary.json').read_text())
    rows = [json.loads(line) for line in (root/'trace.jsonl').open()]
    results = []
    for f in data['fixtures']:
        phases = [f"fixture_{f['fixture']}_closing", f"fixture_{f['fixture']}_reopen"]
        stage = [r for r in rows if r['phase'] in phases]
        truth = sorted((r for r in stage if r['kind']=='target'),key=lambda r:r['source_stamp_ns'])
        measured = measure(stage,truth,'xyz',f['release_start_sim_ns'],f['open_observed_sim_ns'])
        results.append({'fixture':f['fixture'], 'ramp_sim_s':f['ramp_sim_s'], **measured})
    medians = {}
    for duration in sorted({row['ramp_sim_s'] for row in results}):
        drifts = [row['world_drift_after_1_sim_s_m'] for row in results
                  if row['ramp_sim_s']==duration and row['status']=='measured']
        if drifts:
            medians[str(duration)] = statistics.median(drifts)
    result = {'fixtures':results,'median_drift_by_ramp_m':medians}
else:
    root = args.directory
    with (root/'contacts/trace.jsonl').open() as stream:
        rows = [json.loads(line) for line in stream]
    truth = [json.loads(line) for line in (root/'release_source_truth.jsonl').open()]
    if truth and truth[-1]['release_ack_observed_sim_ns'] is not None:
        result = measure(rows,truth,'target_world_m',truth[-1]['release_start_observed_sim_ns'],truth[-1]['release_ack_observed_sim_ns'])
    else:
        result = {'status':'no_source_time_release_window'}
result['note'] = 'Last received jaw contact is a proxy for separation. Truth is interpolated by source stamps, and 1 s is simulated time.'
print(json.dumps(result,indent=2))
