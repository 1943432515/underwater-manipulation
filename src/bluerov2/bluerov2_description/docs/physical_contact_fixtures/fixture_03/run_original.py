"""Diagnostic fixtures using TF placement; not a camera-driven pick/place task."""
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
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

out=Path('/mnt/c/Users/A/Documents/ChatGPT/大四毕设/output/jaw_contact_fixture_03')
out.mkdir(exist_ok=False)
stream=(out/'trace.jsonl').open('w')
rclpy.init(args=[])
n=rclpy.create_node('jaw_contact_fixture')
n.set_parameters([Parameter('use_sim_time',value=True)])
buffer=Buffer(); listener=TransformListener(buffer,n)
phase='initializing'; joints={}; truth=None; truth_count=0; contact_count=0; heartbeat_count=0; attached=False
last_truth_write=0.; last_empty_write=0.
result={'status':'running','fixtures':[],'note':'Ground-truth TF fixture placement. No attach command or visual grasp claim. One direct small joint motion tests physical carrying; this is not a collision-planned mission. Raw contacts recorded independently.'}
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
                         'positions':[vector(p) for p in v.positions],
                         'wrenches':[{'body1':w.body_1_name.data,'force1':vector(w.body_1_wrench.force),
                                      'body2':w.body_2_name.data,'force2':vector(w.body_2_wrench.force)} for w in v.wrenches]})
    contact_count+=len(contacts)
    if contacts or time.monotonic()-last_empty_write>.2:
        last_empty_write=time.monotonic();write({'kind':'contacts','source_stamp_ns':stamp(msg),'contacts':contacts,'joints':joints,'target_xyz':truth})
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
    for offset in [.185]:
        phase=f'{offset}_prepare';jaw(.35);spin(2)
        tf=buffer.lookup_transform('world','bluerov2/alpha5_m1_link',rclpy.time.Time()).transform
        delta=rotated(tf.rotation,[0,0,offset]); p=tf.translation
        xyz=[p.x+delta[0],p.y+delta[1],p.z+delta[2]]
        row={'center_in_m1':[0,0,offset],'spawn_world_xyz':xyz};result['fixtures'].append(row)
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
        phase=f'{offset}_open';before_heartbeat=heartbeat_count;spin(2)
        row['contact_messages_during_open']=heartbeat_count-before_heartbeat
        phase=f'{offset}_closing';before_contacts=contact_count;jaw(.08);spin(6)
        row['contact_pairs_during_close']=contact_count-before_contacts
        row['joints_after_close']=dict(joints);row['target_after_close']=truth
        def relative_sample():
            tf=buffer.lookup_transform('world','bluerov2/alpha5_m1_link',rclpy.time.Time())
            v=[truth[i]-getattr(tf.transform.translation,'xyz'[i]) for i in range(3)]
            from geometry_msgs.msg import Quaternion
            q=tf.transform.rotation
            inverse=Quaternion(x=-q.x,y=-q.y,z=-q.z,w=q.w)
            return {'target_world_xyz':list(truth),'target_in_m1':rotated(inverse,v),
                    'tf_stamp_ns':stamp(tf),'joints':dict(joints)}
        row['before_motion']=relative_sample()
        phase=f'{offset}_move_without_attach'
        action=ActionClient(n,FollowJointTrajectory,'/joint_trajectory_controller/follow_joint_trajectory')
        if not action.wait_for_server(timeout_sec=8):raise RuntimeError('Trajectory server missing')
        goal=FollowJointTrajectory.Goal()
        goal.trajectory.joint_names=['bluerov2/alpha5_axis_'+v for v in ['b','c','d','e']]
        point=JointTrajectoryPoint();point.positions=[joints[v] for v in goal.trajectory.joint_names]
        point.positions[2]+=.15
        point.time_from_start.sec=5
        goal.trajectory.points=[point]
        write({'kind':'direct_fixture_trajectory','joint_names':goal.trajectory.joint_names,'positions':list(point.positions),'seconds':5})
        handle=future(action.send_goal_async(goal))
        if not handle.accepted:raise RuntimeError('Fixture trajectory rejected')
        reply=future(handle.get_result_async(),90)
        row['motion_action_status']=reply.status
        row['motion_error_code']=reply.result.error_code
        if reply.status!=4 or reply.result.error_code!=0:raise RuntimeError('Fixture trajectory failed')
        phase=f'{offset}_hold_after_move';spin(3)
        row['after_motion']=relative_sample()
        row['target_world_displacement_m']=math.dist(row['before_motion']['target_world_xyz'],row['after_motion']['target_world_xyz'])
        row['target_relative_shift_m']=math.dist(row['before_motion']['target_in_m1'],row['after_motion']['target_in_m1'])
        phase=f'{offset}_reopen';jaw(.35);spin(2)
        row['target_after_reopen']=truth
        print(json.dumps(row),flush=True)
    if heartbeat_count==0:raise RuntimeError('No contact sensor messages; no negative result can be inferred')
    result.update(status='completed',contact_pair_count=contact_count,contact_message_count=heartbeat_count)
except BaseException as exc:
    result.update(status='failed',failure=str(exc));raise
finally:
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    stream.close();n.destroy_node();rclpy.shutdown()
