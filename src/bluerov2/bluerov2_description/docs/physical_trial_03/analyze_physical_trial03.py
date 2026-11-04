from pathlib import Path
import json
import math
import re
out=Path('/mnt/c/Users/A/Documents/ChatGPT/大四毕设/output/physical_trial03')
lines=(out/'mission.txt').read_text().splitlines()
stamp=lambda line:float(re.search(r'\[([0-9.]+)\]',line).group(1))
start=next(stamp(v) for v in lines if 'Planning grasp:' in v)
end=next(stamp(v) for v in lines if ']: grasp complete;' in v)
rows=[json.loads(v) for v in (out/'contacts/trace.jsonl').read_text().splitlines()]
prestart=next(stamp(v) for v in lines if 'Planning pregrasp:' in v)
preend=next(stamp(v) for v in lines if ']: pregrasp complete;' in v)
pretargets=[v for v in rows if v['kind']=='target' and prestart<=v['wall_unix_s']<=preend]
precontacts=[v for v in rows if v['kind']=='contacts' and v['contacts'] and prestart<=v['wall_unix_s']<=preend]
targets=[v for v in rows if v['kind']=='target' and start<=v['wall_unix_s']<=end]
contacts=[v for v in rows if v['kind']=='contacts' and v['contacts'] and start<=v['wall_unix_s']<=end]
displaced=next((v for v in targets if math.dist(v['xyz'],[1.54,.05,-1.15])>.005),None)
names=['bluerov2/alpha5_rs1_130_joint','bluerov2/alpha5_rs1_139_joint']
result={'grasp_motion_start_wall':start,'grasp_motion_end_wall':end,'truth_samples':len(targets),
        'pregrasp_motion_start_wall':prestart,'pregrasp_motion_end_wall':preend,
        'pregrasp_max_target_displacement_m':max(math.dist(v['xyz'],[1.54,.05,-1.15]) for v in pretargets),
        'pregrasp_contact_message_count':len(precontacts),'pregrasp_first_contact':precontacts[0] if precontacts else None,
        'pregrasp_collision_pairs':sorted({(c['collision1'],c['collision2']) for v in precontacts for c in v['contacts']}),
        'max_target_displacement_in_grasp_m':max(math.dist(v['xyz'],[1.54,.05,-1.15]) for v in targets),
        'first_target_over_5mm':displaced,
        'first_contact':contacts[0] if contacts else None,
        'contact_message_count_in_grasp':len(contacts),
        'jaw_ranges_in_grasp':{name:[min(v['joints'][name] for v in targets),max(v['joints'][name] for v in targets)] for name in names},
        'collision_pairs_in_grasp':sorted({(c['collision1'],c['collision2']) for v in contacts for c in v['contacts']}),
        'note':'Wall-time windows match task log with passive received observations. Source stamps retained; no exact sensor synchronization or universal causal proof.'}
(out/'approach_failure_analysis.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps({k:v for k,v in result.items() if k not in ['first_contact','first_target_over_5mm','pregrasp_first_contact']},indent=2))
