from pathlib import Path
import json
import math
import re
out=Path('/mnt/c/Users/A/Documents/ChatGPT/大四毕设/output')
lines=(out/'repeat_trial_11.log').read_text().splitlines()
start=float(re.search(r'\[([0-9.]+)\]',lines[0]).group(1))
grasp_start=next(float(re.search(r'\[([0-9.]+)\]',line).group(1)) for line in lines if 'Planning grasp:' in line)
grasp_end=next(float(re.search(r'\[([0-9.]+)\]',line).group(1)) for line in lines if ']: grasp complete;' in line)
trace=[json.loads(line) for line in (out/'candidate_trial11_trace/trace.jsonl').read_text().splitlines()]
attach=next(v['received_wall_unix_s'] for v in trace if v['kind']=='grasp_state' and v['state']=='attached')
points=[v for v in trace if v['kind']=='target' and start<=v['received_wall_unix_s']<attach]
endpoints=[v for v in points if grasp_start<=v['received_wall_unix_s']<=grasp_end]
left='bluerov2/alpha5_rs1_130_joint';right='bluerov2/alpha5_rs1_139_joint'
result={'mission_start_wall':start,'grasp_start_wall':grasp_start,'grasp_end_wall':grasp_end,'attached_received_wall':attach,
        'pre_attach_target_samples':len(points),'max_pre_attach_target_displacement_m':max(math.dist(v['xyz'],[1.54,.1,-1.15]) for v in points),
        'grasp_motion_samples':len(endpoints),'max_grasp_motion_target_displacement_m':max(math.dist(v['xyz'],[1.54,.1,-1.15]) for v in endpoints),
        'left_grasp_motion_joint_range_rad':[min(v['arm_and_jaw_positions'][left] for v in endpoints),max(v['arm_and_jaw_positions'][left] for v in endpoints)],
        'right_grasp_motion_joint_range_rad':[min(v['arm_and_jaw_positions'][right] for v in endpoints),max(v['arm_and_jaw_positions'][right] for v in endpoints)],
        'note':'Log/trace received wall-time alignment; source and joint stamps retained in raw trace. No contact sensor or force proof.'}
(out/'candidate_trial11_trace_analysis.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
