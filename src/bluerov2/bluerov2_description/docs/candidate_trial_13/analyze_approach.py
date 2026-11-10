from pathlib import Path
import json, math, re
root=Path(__file__).resolve().parent
lines=(root/'mission.txt').read_text().splitlines()
stamp=lambda line: float(re.search(r'\[([0-9.]+)\]',line).group(1))
start=stamp(lines[0])
grasp_start=next(stamp(v) for v in lines if 'Planning grasp:' in v)
grasp_end=next(stamp(v) for v in lines if ']: grasp complete;' in v)
trace=[json.loads(v) for v in (root/'approach_trace.jsonl').read_text().splitlines()]
attach=next(v['received_wall_unix_s'] for v in trace if v['kind']=='grasp_state' and v['state']=='attached')
origin=json.loads((root/'run.json').read_text())['target_world_xyz']
points=[v for v in trace if v['kind']=='target' and start<=v['received_wall_unix_s']<attach]
grasp=[v for v in points if grasp_start<=v['received_wall_unix_s']<=grasp_end]
result={'pre_attach_target_samples':len(points),'max_pre_attach_displacement_m':max(math.dist(v['xyz'],origin) for v in points),
        'grasp_motion_samples':len(grasp),'max_grasp_motion_displacement_m':max(math.dist(v['xyz'],origin) for v in grasp),
        'jaw_ranges_rad':{name:[min(v['arm_and_jaw_positions'][name] for v in grasp),max(v['arm_and_jaw_positions'][name] for v in grasp)]
                          for name in ['bluerov2/alpha5_rs1_130_joint','bluerov2/alpha5_rs1_139_joint']},
        'note':'Received wall-time windows; no contact force proof or strict sensor synchronization.'}
(root/'approach_analysis.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
