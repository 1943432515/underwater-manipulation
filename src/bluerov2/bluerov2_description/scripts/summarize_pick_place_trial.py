#!/usr/bin/env python3
"""Summarize one trial without equating workflow completion to physical grasp proof."""
import argparse
import hashlib
import json
import math
import re
from pathlib import Path


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--log',required=True)
    parser.add_argument('--truth')
    parser.add_argument('--exit-code',required=True,type=int)
    parser.add_argument('--revision',required=True)
    parser.add_argument('--output',required=True)
    args=parser.parse_args()
    output=Path(args.output)
    if output.exists(): parser.error('Output already exists; select a unique path')
    log=Path(args.log).read_text(encoding='utf-8-sig')
    truth=json.loads(Path(args.truth).read_text()) if args.truth else None
    events=truth.get('events',[]) if truth else []
    states=[e.get('state') for e in events]
    attached_then_detached=any(state=='attached' and 'detached' in states[i+1:] for i,state in enumerate(states))
    completed='Pick-and-place cycle completed' in log
    result={'revision':args.revision,'task_exit_code':args.exit_code,
            'log_sha256':hashlib.sha256(log.encode()).hexdigest(),
            'task_completion_logged':completed,'attached_then_detached':attached_then_detached,
            'workflow_complete':args.exit_code==0 and completed and attached_then_detached,
            'note':'Workflow completion is distinct from placement accuracy, repeatability and frictional grasp proof.'}
    for key,pattern in [('grasp_error_m',r'Grasp alignment.*?error=([0-9.]+) m'),
                        ('placement_ik_error_m',r'Placement IK center error=([0-9.]+) m'),
                        ('placement_estimated_error_m',r'Executed placement center error=([0-9.]+) m')]:
        result[key]=[float(v) for v in re.findall(pattern,log)]
    if truth:
        goal=truth.get('goal_base_m',[.55,.20,-.12])
        if len(goal)!=3 or not all(math.isfinite(v) for v in goal): raise ValueError('Invalid truth goal')
        valid=[]
        for sample in truth.get('samples',[]):
            point=sample.get('object_in_base_m',[])
            if len(point)==3 and all(math.isfinite(v) for v in point):
                valid.append(dict(sample,recomputed_position_error_m=math.dist(point,goal)))
        result.update(goal_base_m=goal,truth_sample_count=len(valid),first_truth=valid[0] if valid else None,
                      last_truth=valid[-1] if valid else None,truth_timing_note=truth.get('note'))
        result['truth_sha256']=hashlib.sha256(Path(args.truth).read_bytes()).hexdigest()
    else:
        result['truth_sample_count']=0
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))


if __name__=='__main__': main()
