import json
from pathlib import Path
import subprocess
import sys
scripts=Path('/home/qx012/underwater_ws/src/bluerov2/bluerov2_description/scripts')
base=Path('/mnt/c/Users/A/Documents/ChatGPT/大四毕设/output')
out=base/'physical_trial14';out.mkdir(exist_ok=False)
state={'revision':'6f3e478','release_ramp_sim_s':0.0,'release_gate_m':0.003,'transport_mode':'physical_contact','ROS_DOMAIN_ID':168,'GZ_PARTITION':'candidate_clean_repro',
       'wrist_roll_rad':0.0,'pregrasp_distance_m':0.13,'lateral_offset_m':-0.06,'target_world_xyz':[1.54,.05,-1.15],'status':'running'}
def save():(out/'run.json').write_text(json.dumps(state,indent=2)+'\n')
def run(path,args,log):
    with (out/log).open('w') as stream:return subprocess.run([sys.executable,str(path),*args],stdout=stream,stderr=subprocess.STDOUT).returncode
logs=[];processes=[]
save()
for path,args,name in [(base/'record_physical_truth_window.py',['--output',str(out/'truth.json'),'--timeout','900'],'observer'),
                       (base/'record_physical_contacts_normals.py',['--output-dir',str(out/'contacts'),'--timeout','900'],'contacts'),
                       (scripts/'record_approach_trace.py',['--output-dir',str(out/'approach'),'--seconds','900'],'approach')]:
    stream=(out/(name+'.txt')).open('w');logs.append(stream)
    processes.append(subprocess.Popen([sys.executable,str(path),*args],stdout=stream,stderr=subprocess.STDOUT))
try:
    state['phase']='reset';save()
    state['reset_exit_code']=run(scripts/'reset_pick_place_trial.py',['--ros-args','-p','target_world_xyz:=[1.54, 0.05, -1.15]'],'reset.txt')
    if state['reset_exit_code']:raise RuntimeError('Reset failed')
    state['phase']='mission';save();print('RESET_OK; PHYSICAL_MISSION_START',flush=True)
    state['mission_exit_code']=run(scripts/'autonomous_pick_place.py',['--ros-args','-p','transport_mode:=physical_contact','-p','ik_wrist_roll_seed:=0.0','-p','pregrasp_distance:=0.13','-p','physical_pregrasp_lateral_offset:=-0.06','-p','physical_release_ramp_seconds:=0.0','-p','position_tolerance:=0.003'],'mission.txt')
    if state['mission_exit_code']:raise RuntimeError('Physical mission failed; preserve current state')
    state['observer_exit_code']=processes[0].wait(timeout=15)
    if state['observer_exit_code']:raise RuntimeError('Physical release truth incomplete')
    state['audit_exit_code']=run(scripts/'audit_release.py',['--seconds','1','--output',str(out/'scene_audit.json')],'scene_audit.txt')
    if state['audit_exit_code']:raise RuntimeError('Final scene audit failed')
    audit=json.loads((out/'scene_audit.json').read_text())
    if audit['attached_object_ids'] or 'carry_sphere_test' not in audit['world_object_ids']:raise RuntimeError('Invalid final scene')
    truth=json.loads((out/'truth.json').read_text())
    if not truth['observed_transport_and_release'] or not truth['samples']:raise RuntimeError('Release not observed')
    state.update(status='workflow_completed',phase='done',first_error_m=truth['samples'][0]['error_to_command_m'],last_observed_error_m=truth['samples'][-1]['error_to_command_m'])
    save();print('PHYSICAL_WORKFLOW_COMPLETED',flush=True)
except BaseException as exc:
    state.update(status='failed',failure=str(exc));save();raise
finally:
    for process in processes:
        if process.poll() is None:
            process.terminate()
            try:process.wait(timeout=5)
            except subprocess.TimeoutExpired:process.kill();process.wait()
    for stream in logs:stream.close()
