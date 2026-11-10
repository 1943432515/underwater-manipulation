import json
import math
from pathlib import Path

root=Path(__file__).resolve().parent/'physical_trial09'
rows=[json.loads(line) for line in (root/'contacts/trace.jsonl').open()]
targets=[row for row in rows if row['kind']=='target']
events={}
for label, timestamp in [('before_place',1793910841.566968065),('before_correction',1793910864.567814801),('after_correction',1793910870.905410198)]:
    row=min(targets,key=lambda v:abs(v['wall_unix_s']-timestamp))
    events[label]={key:row[key] for key in ('wall_unix_s','source_stamp_ns','xyz','joints')}
a,b=(events[key] for key in ('before_correction','after_correction'))
result={'events':events,'correction_world_target_displacement_m':math.dist(a['xyz'],b['xyz']),
        'correction_joint_delta_rad':{k:b['joints'][k]-v for k,v in a['joints'].items()},
        'note':'Nearest target recorder receipts to task log events. Joint values are last received, not timestamp-synchronized.'}
print(json.dumps(result,indent=2))
