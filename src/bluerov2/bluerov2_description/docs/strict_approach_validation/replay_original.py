"""Planning-scene replay only: no robot/target physics motion commands."""
from pathlib import Path
import json
import sys
import rclpy
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from moveit_msgs.msg import PlanningScene,CollisionObject
from moveit_msgs.srv import ApplyPlanningScene,GetStateValidity
from shape_msgs.msg import SolidPrimitive
sys.path.insert(0,'/home/qx012/underwater_ws/src/bluerov2/bluerov2_description/scripts')
from autonomous_pick_place import AutonomousPickPlace
base=Path('/mnt/c/Users/A/Documents/ChatGPT/大四毕设/output')
output=base/'approach_collision_replay.json'
if output.exists():raise RuntimeError('Output exists')
data=json.loads((base/'physical_trial02/approach_failure_analysis.json').read_text())
rows=[json.loads(v) for v in (base/'physical_trial02/contacts/trace.jsonl').read_text().splitlines()]
records=[v for v in rows if v['kind']=='contacts' and v['contacts'] and data['pregrasp_motion_start_wall']<=v['wall_unix_s']<=data['pregrasp_motion_end_wall']]
rclpy.init(args=['--ros-args','-p','transport_mode:=physical_contact'])
n=AutonomousPickPlace();result={'attempts':[],'note':'Replays received recorded joints/target pose in MoveIt only; not exact source-time synchronization. No physics commands.'}
saved=None
try:
    saved=n.planning_scene()
    if saved.robot_state.attached_collision_objects:raise RuntimeError('Payload already present')
    n.handoff_payload_scene(True)
    validity=n.create_client(GetStateValidity,'/check_state_validity')
    if not validity.wait_for_service(timeout_sec=8):raise RuntimeError('Validity service unavailable')
    for row in records[::max(1,len(records)//12)]:
        if row['target_xyz'] is None:continue
        scene=PlanningScene(is_diff=True)
        obj=CollisionObject(id=n.target_id,operation=CollisionObject.ADD)
        obj.header.frame_id='world'
        pose=Pose();pose.position.x,pose.position.y,pose.position.z=row['target_xyz'];pose.orientation.w=1.
        obj.primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE,dimensions=[.015])];obj.primitive_poses=[pose]
        scene.world.collision_objects=[obj]
        reply=n.spin_future(n.apply_scene_client.call_async(ApplyPlanningScene.Request(scene=scene)),10,'replay target')
        if not reply.success:raise RuntimeError('Replay target update failed')
        req=GetStateValidity.Request();req.group_name='alpha5';req.robot_state.is_diff=True
        req.robot_state.joint_state=JointState(name=list(row['joints']),position=list(row['joints'].values()))
        n.configure_approach_collisions(True)
        permissive=n.spin_future(validity.call_async(req),10,'permissive validity')
        n.configure_approach_collisions(False)
        strict=n.spin_future(validity.call_async(req),10,'strict validity')
        pairs=[(c.contact_body_1,c.contact_body_2) for c in strict.contacts]
        entry={'wall_unix_s':row['wall_unix_s'],'source_stamp_ns':row['source_stamp_ns'],
               'permissive_valid':permissive.valid,'strict_valid':strict.valid,'strict_contacts':pairs}
        result['attempts'].append(entry)
        if permissive.valid and not strict.valid and any(n.target_id in p and any('rs1_139' in x for x in p) for p in pairs):
            result['identified_root_collision_rejected']=True;break
    if not result.get('identified_root_collision_rejected'):raise RuntimeError('No decisive root-collision replay')
    result['status']='validated'
finally:
    if saved is not None and n.scene_payload_owned:
        restore=PlanningScene(is_diff=True);restore.allowed_collision_matrix=saved.allowed_collision_matrix
        restore.world.collision_objects=[v for v in saved.world.collision_objects if v.id==n.target_id]
        reply=n.spin_future(n.apply_scene_client.call_async(ApplyPlanningScene.Request(scene=restore)),10,'restore replay scene')
        if not reply.success:raise RuntimeError('Replay restore rejected')
        n.handoff_payload_scene(False)
    output.write_text(json.dumps(result,indent=2)+'\n')
    n.destroy_node();rclpy.shutdown()
print(json.dumps(result,indent=2))
