from pathlib import Path
import json
root = Path(__file__).resolve().parent
for trial in ('06','08','09','10'):
    rows = [json.loads(line) for line in (root/f'physical_trial{trial}'/'contacts/trace.jsonl').open()]
    print(trial)
    for phase in ('approach_started','visual_lock_acquired','payload_scene_added'):
        q = [v['joints']['bluerov2/alpha5_axis_b'] for v in rows if v['kind']=='target' and v['phase']==phase and 'bluerov2/alpha5_axis_b' in v['joints']]
        if q:
            print(phase, 'N',len(q),'min',round(min(q),5),'max',round(max(q),5),'first',round(q[0],5),'last',round(q[-1],5))
