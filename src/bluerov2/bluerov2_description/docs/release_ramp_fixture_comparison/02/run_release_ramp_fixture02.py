"""Diagnostic fixtures using TF placement; not a camera-driven pick/place task."""
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from tf2_ros import Buffer, TransformListener
from ros_gz_interfaces.msg import Contacts, Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from moveit_msgs.srv import GetPlanningScene
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory

out=Path('/mnt/c/Users/A/Documents/ChatGPT/大四毕设/output/release_ramp_fixture_02')
out.mkdir(exist_ok=False)
stream=(out/'trace.jsonl').open('w')
import sys
sys.path.insert(0,'/home/qx012/underwater_ws/src/bluerov2/bluerov2_description/scripts')
from autonomous_pick_place import AutonomousPickPlace
rclpy.init(args=['--ros-args','-p','require_bilateral_contact:=true'])
n=AutonomousPickPlace()
n.set_parameters([Parameter('use_sim_time',value=True)])
buffer=Buffer(); listener=TransformListener(buffer,n)
phase='initializing'; joints={}; truth=None; truth_count=0; contact_count=0; heartbeat_count=0; attached=False
last_truth_write=0.; last_empty_write=0.
result={'status':'running','fixtures':[],'note':'Ground-truth TF fixture placement. No attach command, arm motion or visual grasp claim. Raw contacts recorded independently.'}
def stamp(msg):return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
def write(data):
    data.update(wall_unix_s=time.time(),phase=phase)
    stream.write(json.dumps(data)+'\n');stream.flush()
def on_joint(msg):
    global joints
    joints={name:value for name,value in zip(msg.name,msg.position) if 'alpha5_' in name}
def on_truth(msg):
    global truth,truth_count,last_truth_write
    p=msg.pose.position;truth=[p.x,p.y,p.z];truth_count+=1
    if time.monotonic()-last_truth_write>.05:
        last_truth_write=time.monotonic();write({'kind':'target','source_stamp_ns':stamp(msg),'xyz':truth,'joints':joints})
def vector(v):return [v.x,v.y,v.z]
def on_contacts(msg):
    global contact_count,heartbeat_count,last_empty_write
    heartbeat_count+=1
    contacts=[]
    for v in msg.contacts:
        contacts.append({'collision1':v.collision1.name,'collision2':v.collision2.name,'depths':list(v.depths),
                         'positions':[vector(p) for p in v.positions], 'normals':[vector(p) for p in v.normals],
                         'wrenches':[{'body1':w.body_1_name.data,'force1':vector(w.body_1_wrench.force),
                                      'body2':w.body_2_name.data,'force2':vector(w.body_2_wrench.force)} for w in v.wrenches]})
    contact_count+=len(contacts)
    if contacts or time.monotonic()-last_empty_write>.2:
        last_empty_write=time.monotonic();write({'kind':'contacts','source_stamp_ns':stamp(msg),'contacts':contacts,'frame_id':msg.header.frame_id,'joints':joints,'target_xyz':truth})
def on_state(msg):
    global attached
    write({'kind':'grasp_state','state':msg.data})
    if msg.data=='attached':attached=True
subs=[n.create_subscription(JointState,'/bluerov2/joint_states',on_joint,10),
      n.create_subscription(PoseStamped,'/bluerov2/target_pose_gt_stamped',on_truth,qos_profile_sensor_data),
      n.create_subscription(Contacts,'/bluerov2/target_contacts',on_contacts,qos_profile_sensor_data),
      n.create_subscription(String,'/bluerov2/grasp_state',on_state,10)]
def spin(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        rclpy.spin_once(n,timeout_sec=.05)
        if attached:raise RuntimeError('Unexpected attachment during no-attach fixture')
def future(f,timeout=12):
    rclpy.spin_until_future_complete(n,f,timeout_sec=timeout)
    if not f.done() or f.result() is None:raise RuntimeError('Service timeout')
    return f.result()
def call(type_,name,request):
    c=n.create_client(type_,name)
    if not c.wait_for_service(timeout_sec=8):raise RuntimeError('Service missing: '+name)
    return future(c.call_async(request))
pc=AsyncParameterClient(n,'/bluerov2/pose_and_arm_hold')
def jaw(angle):
    if not pc.wait_for_services(timeout_sec=8):raise RuntimeError('Hold unavailable')
    response=future(pc.set_parameters([Parameter('jaw_angle',value=angle)]))
    if not all(v.successful for v in response.results):raise RuntimeError('Jaw command rejected')
    write({'kind':'command','jaw_angle':angle})
def rotated(q,v):
    x,y,z,w=q.x,q.y,q.z,q.w
    tx,ty,tz=2*(y*v[2]-z*v[1]),2*(z*v[0]-x*v[2]),2*(x*v[1]-y*v[0])
    return [v[0]+w*tx+y*tz-z*ty,v[1]+w*ty+z*tx-x*tz,v[2]+w*tz+x*ty-y*tx]
try:
    spin(2)
    request=GetPlanningScene.Request();request.components.components=4
    if call(GetPlanningScene,'/get_planning_scene',request).scene.robot_state.attached_collision_objects:raise RuntimeError('Object already attached')
    for index, duration in enumerate([0.0, 0.8, 0.8, 0.0], 1):
        offset = .17932672599554567
        prefix = f"fixture_{index}"
        n.physical_release_ramp_seconds = duration
        phase=f'{prefix}_prepare';jaw(.35);spin(2)
        tf=buffer.lookup_transform('world','bluerov2/alpha5_m1_link',rclpy.time.Time()).transform
        delta=rotated(tf.rotation,[-.00385375890339712,-.00017894411308172486,offset]); p=tf.translation
        xyz=[p.x+delta[0],p.y+delta[1],p.z+delta[2]]
        row={'fixture':index,'ramp_sim_s':duration,'center_in_m1':[-.00385375890339712,-.00017894411308172486,offset],'spawn_world_xyz':xyz};result['fixtures'].append(row)
        req=DeleteEntity.Request();req.entity.name='carry_sphere_test';req.entity.type=Entity.MODEL
        if not call(DeleteEntity,'/world/ocean/remove',req).success:raise RuntimeError('Delete rejected')
        spin(1)
        req=SpawnEntity.Request();fac=req.entity_factory;fac.name='carry_sphere_test'
        fac.sdf_filename=get_package_share_directory('bluerov2_description')+'/models/carry_sphere_test/model.sdf'
        fac.relative_to='world';fac.pose.position.x,fac.pose.position.y,fac.pose.position.z=xyz;fac.pose.orientation.w=1.
        before=truth_count
        if not call(SpawnEntity,'/world/ocean/create',req).success:raise RuntimeError('Spawn rejected')
        end=time.monotonic()+10
        while time.monotonic()<end:
            spin(.05)
            if truth_count>before and truth is not None and math.dist(xyz,truth)<.005:break
        else:raise RuntimeError('Spawn truth not verified')
        phase=f'{prefix}_open';before_heartbeat=heartbeat_count;spin(2)
        row['contact_messages_during_open']=heartbeat_count-before_heartbeat
        phase=f'{prefix}_closing';before_contacts=contact_count
        try:
            n.close_and_verify_grasp(timeout=4.)
            row['contact_gate_confirmed']=True
        except TimeoutError as exc:
            row['contact_gate_confirmed']=False
            row['contact_gate_rejection']=str(exc)
        spin(1)
        if not row['contact_gate_confirmed']:
            raise RuntimeError('Contact gate result disagrees with fixture expectation')
        row['contact_pairs_during_close']=contact_count-before_contacts
        row['joints_after_close']=dict(joints);row['target_after_close']=truth
        phase=f'{prefix}_reopen'
        row['release_start_sim_ns'] = n.get_clock().now().nanoseconds
        n.open_physical_release_jaws()
        n.wait_for_gripper(n.jaw_open_angle)
        row['open_observed_sim_ns'] = n.get_clock().now().nanoseconds
        stop = row['open_observed_sim_ns'] + 1_500_000_000
        wall_deadline = time.monotonic() + 15
        while n.get_clock().now().nanoseconds < stop:
            if time.monotonic() >= wall_deadline:
                raise RuntimeError("Simulation clock did not reach release observation horizon")
            spin(.05)
        row['target_after_reopen']=truth
        print(json.dumps(row),flush=True)
    if heartbeat_count==0:raise RuntimeError('No contact sensor messages; no negative result can be inferred')
    result.update(status='completed',contact_pair_count=contact_count,contact_message_count=heartbeat_count)
except BaseException as exc:
    result.update(status='failed',failure=str(exc));raise
finally:
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    stream.close();n.destroy_node();rclpy.shutdown()
