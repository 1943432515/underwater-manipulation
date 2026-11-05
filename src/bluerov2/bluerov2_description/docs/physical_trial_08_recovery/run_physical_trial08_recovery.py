import json
from pathlib import Path
import subprocess
import sys
import time

import rclpy

scripts = Path('/home/qx012/underwater_ws/src/bluerov2/bluerov2_description/scripts')
sys.path.insert(0, str(scripts))
from autonomous_pick_place import AutonomousPickPlace

base = Path(__file__).resolve().parent
out = base / 'physical_trial08_recovery'
out.mkdir(exist_ok=False)
state = {'revision': sys.argv[1], 'status': 'running', 'target_world_xyz': [1.54,.05,-1.15],
         'note': 'Continuation of the retained grasp in trial 08. No reset or new grasp.'}
def save():
    (out / 'run.json').write_text(json.dumps(state, indent=2)+'\n')

logs = [(out / name).open('w') for name in ('observer.txt','contacts.txt')]
recorders = [
    subprocess.Popen([sys.executable, str(base/'record_physical_truth.py'), '--output', str(out/'truth.json'), '--timeout','120'], stdout=logs[0],stderr=subprocess.STDOUT),
    subprocess.Popen([sys.executable, str(base/'record_physical_contacts.py'), '--output-dir', str(out/'contacts'), '--timeout','120'], stdout=logs[1],stderr=subprocess.STDOUT),
]
save()
rclpy.init(args=['--ros-args','-p','transport_mode:=physical_contact','-p','ik_wrist_roll_seed:=1.57079632679'])
node = AutonomousPickPlace()
try:
    deadline = time.monotonic() + 8.0
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.latest_joint_state is not None and node.contact_confirmation.confirmed(node.get_clock().now().nanoseconds, time.monotonic()):
            break
    else:
        raise RuntimeError('Retained bilateral contact could not be verified')
    node.monitor_physical_contact = True
    node.handoff_payload_scene(True)
    link, node.payload_offset = node.attached_center_offset()
    node.phase('payload_scene_added')
    node.verify_physical_placement(link)
    node.release_physical_payload()
    if recorders[0].wait(timeout=15) != 0:
        raise RuntimeError('Independent release truth is incomplete')
    truth = json.loads((out/'truth.json').read_text())
    with (out/'scene_audit.txt').open('w') as log:
        subprocess.run([sys.executable, str(scripts/'audit_release.py'), '--seconds','1','--output',str(out/'scene_audit.json')], stdout=log,stderr=subprocess.STDOUT,check=True)
    audit = json.loads((out/'scene_audit.json').read_text())
    if audit['attached_object_ids'] or 'carry_sphere_test' not in audit['world_object_ids']:
        raise RuntimeError('Final scene ownership is invalid')
    state.update(status='recovery_completed',first_error_m=truth['samples'][0]['error_to_command_m'],
                 two_second_error_m=truth['samples'][-1]['error_to_command_m'])
    save()
    print(json.dumps(state),flush=True)
except BaseException as exc:
    state.update(status='failed',failure=str(exc))
    save()
    raise
finally:
    node.destroy_node()
    rclpy.shutdown()
    for recorder in recorders:
        if recorder.poll() is None:
            recorder.terminate()
        recorder.wait(timeout=10)
    for log in logs:
        log.close()
