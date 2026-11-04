#!/usr/bin/env python3
"""Run a frozen three-position simulation batch, stopping on the first failure."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output-dir',required=True)
parser.add_argument('--robot-revision',required=True)
args=parser.parse_args()
root=Path(args.output_dir)
root.mkdir(parents=True,exist_ok=False)
scripts=Path(__file__).resolve().parent
tracked=[scripts/name for name in ['autonomous_pick_place.py','reset_pick_place_trial.py','record_pick_place_truth.py','target_scene_object.py','grasp_manager.py','pose_hold_publisher.py']]
tracked += [scripts.parent/'urdf/bluerov2.xacro',scripts.parent/'config/moveit/bluerov2.srdf',scripts.parent/'config/moveit/kinematics.yaml']
def hashes(): return {str(p.relative_to(scripts.parent)):hashlib.sha256(p.read_bytes()).hexdigest() for p in tracked}
initial=hashes()
manifest={'robot_revision':args.robot_revision,'robot_files_sha256':initial,
          'ros_domain_id':os.environ.get('ROS_DOMAIN_ID'),'gz_partition':os.environ.get('GZ_PARTITION'),
          'status':'running','trials':[],'note':'Same ongoing world; model and sensor source timestamps are not available in the truth Pose topics.'}
def save(): (root/'batch_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
def run(script,arguments,output):
    with output.open('w') as stream:
        return subprocess.run([sys.executable,str(scripts/script),*arguments],stdout=stream,stderr=subprocess.STDOUT).returncode
save()
try:
    for number,y in [(7,.05),(8,.10),(9,.0)]:
        if hashes()!=initial: raise RuntimeError('Frozen robot files changed; stop before another trial')
        directory=root/f'trial_{number:02d}'
        directory.mkdir()
        trial={'trial':number,'target_world_xyz':[1.54,y,-1.15],'status':'starting'}
        manifest['trials'].append(trial)
        save()
        print(f'TRIAL {number} START world_target={trial["target_world_xyz"]}',flush=True)
        observer_log=(directory/'observer.txt').open('w')
        observer=subprocess.Popen([sys.executable,str(scripts/'record_pick_place_truth.py'),'--output',str(directory/'truth.json'),'--timeout','900'],stdout=observer_log,stderr=subprocess.STDOUT)
        try:
            trial['phase']='reset';save()
            trial['reset_exit_code']=run('reset_pick_place_trial.py',['--ros-args','-p',f'target_world_xyz:=[1.54, {y}, -1.15]'],directory/'reset.txt')
            if trial['reset_exit_code']!=0: raise RuntimeError('Reset failed; inspect reset.txt')
            print(f'TRIAL {number} RESET_OK; MISSION_START',flush=True)
            trial['phase']='mission';save()
            started=time.monotonic()
            trial['mission_exit_code']=run('autonomous_pick_place.py',['--ros-args','-p','ik_wrist_roll_seed:=1.57079632679'],directory/'mission.txt')
            trial['mission_wall_s']=time.monotonic()-started
            if trial['mission_exit_code']!=0: raise RuntimeError('Mission failed; preserve current robot state')
            trial['phase']='truth';save()
            trial['observer_exit_code']=observer.wait(timeout=15)
            if trial['observer_exit_code']!=0: raise RuntimeError('Independent release evidence incomplete')
            trial['phase']='final_scene';save()
            trial['audit_exit_code']=run('audit_release.py',['--seconds','1','--output',str(directory/'scene_audit.json')],directory/'scene_audit.txt')
            if trial['audit_exit_code']!=0: raise RuntimeError('Final scene audit failed')
            audit=json.loads((directory/'scene_audit.json').read_text())
            if audit['attached_object_ids'] or 'carry_sphere_test' not in audit['world_object_ids']:
                raise RuntimeError('Final scene not detached with world target')
            rc=run('summarize_pick_place_trial.py',['--log',str(directory/'mission.txt'),'--truth',str(directory/'truth.json'),'--exit-code',str(trial['mission_exit_code']),'--revision',args.robot_revision,'--output',str(directory/'summary.json')],directory/'summary.txt')
            if rc!=0: raise RuntimeError('Summary failed')
            summary=json.loads((directory/'summary.json').read_text())
            if not summary['workflow_complete']: raise RuntimeError('Workflow completion not proven')
            trial.update(status='workflow_completed',phase='done',first_error_m=summary['first_truth']['recomputed_position_error_m'],two_second_error_m=summary['last_truth']['recomputed_position_error_m'])
            save()
            print(f'TRIAL {number} COMPLETE first_error_m={trial["first_error_m"]:.6f} two_second_error_m={trial["two_second_error_m"]:.6f}',flush=True)
        except BaseException as exc:
            trial.update(status='failed',failure=str(exc));save()
            raise
        finally:
            if observer.poll() is None:
                observer.terminate()
                try: observer.wait(timeout=5)
                except subprocess.TimeoutExpired: observer.kill();observer.wait()
            observer_log.close()
    manifest['status']='completed';save()
    print('BATCH_COMPLETED',flush=True)
except BaseException as exc:
    manifest.update(status='stopped',reason=str(exc));save()
    raise
