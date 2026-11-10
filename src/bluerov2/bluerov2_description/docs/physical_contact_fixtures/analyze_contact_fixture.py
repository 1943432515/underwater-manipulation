"""Summarize raw contact traces without inferring a full-task success rate."""
import argparse
import json
import math
from pathlib import Path
import statistics
import zipfile

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--trace',required=True)
parser.add_argument('--output',required=True)
args=parser.parse_args()
trace=Path(args.trace); output=Path(args.output)
if output.exists():parser.error('Output exists')
if trace.suffix=='.zip':
    with zipfile.ZipFile(trace) as z: lines=z.read('trace.jsonl').decode().splitlines()
else:lines=trace.read_text().splitlines()
rows=[json.loads(v) for v in lines]
phases={}
for phase in sorted({v['phase'] for v in rows}):
    samples=[v for v in rows if v['phase']==phase and v['kind']=='contacts']
    pairs=[c for v in samples for c in v['contacts']]
    both=[v for v in samples if all(any(finger in c['collision1'] or finger in c['collision2'] for c in v['contacts'])
                                  for finger in ['alpha5_rs1_130_link','alpha5_rs1_139_link'])]
    forces=[math.sqrt(sum(x*x for x in w['force1'])) for c in pairs for w in c['wrenches']]
    depths=[x for c in pairs for x in c['depths']]
    stamps=sorted({v['source_stamp_ns'] for v in both})
    phases[phase]={'contact_message_count':len(samples),'contact_pair_count':len(pairs),'both_fingers_message_count':len(both),
                   'unique_both_finger_stamps':len(stamps),'both_finger_stamp_span_s':(stamps[-1]-stamps[0])/1e9 if stamps else None,
                   'max_depth_m':max(depths) if depths else None,'median_force_magnitude_n':statistics.median(forces) if forces else None,
                   'max_force_magnitude_n':max(forces) if forces else None,
                   'collision_pairs':sorted({(v['collision1'],v['collision2']) for v in pairs})}
result={'phases':phases,'attached_events':[v for v in rows if v['kind']=='grasp_state' and v['state']=='attached'],
        'direct_motion_commands':[v for v in rows if v['kind']=='direct_fixture_trajectory'],
        'note':'Sensor emits contact events, not an empty-message heartbeat in this runtime. Absence alone does not prove negative detection. Repeated two-finger contact does not prove transport; compare measured relative motion separately. Forces are simulator outputs, not calibrated physical hardware forces.'}
output.write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps({phase:{k:v for k,v in data.items() if k!='collision_pairs'} for phase,data in phases.items()},indent=2))
