from pathlib import Path
import json
import sys
import time
import rclpy
sys.path.insert(0,'/home/qx012/underwater_ws/src/bluerov2/bluerov2_description/scripts')
from autonomous_pick_place import AutonomousPickPlace
out=Path('/mnt/c/Users/A/Documents/ChatGPT/大四毕设/output/physical_trial01/recovery.json')
if out.exists():raise RuntimeError('Recovery output exists')
rclpy.init(args=['--ros-args','-p','transport_mode:=physical_contact'])
n=AutonomousPickPlace()
result={'purpose':'Open jaws and restore scene ownership after failed first physical mission; no Gazebo attachment, detach or respawn command.'}
try:
    end=time.monotonic()+2
    while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
    scene=n.planning_scene()
    result['before_attached_scene_ids']=[v.object.id for v in scene.robot_state.attached_collision_objects]
    _,n.payload_offset=n.attached_center_offset()
    n.handoff_payload_scene(True)
    result['claim_ack']=n.scene_owner_state
    n.set_jaw_angle(n.jaw_open_angle);n.wait_for_gripper(n.jaw_open_angle)
    n.apply_payload_scene(False)
    n.handoff_payload_scene(False)
    result['release_ack']=n.scene_owner_state
    scene=n.planning_scene()
    result['after_attached_scene_ids']=[v.object.id for v in scene.robot_state.attached_collision_objects]
    result['after_world_ids']=[v.id for v in scene.world.collision_objects]
    assert not result['after_attached_scene_ids'] and n.target_id in result['after_world_ids']
    result['status']='recovered'
finally:
    out.write_text(json.dumps(result,indent=2)+'\n')
    n.destroy_node();rclpy.shutdown()
