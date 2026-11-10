"""Diagnostic fixtures using TF placement; not a camera-driven pick/place task."""
import json
import math
from pathlib import Path
import time
import rclpy
from collections import deque
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from geometry_msgs.msg import Quaternion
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

base = Path(__file__).resolve().parent
out = base / 'bounded_step_replay_01'
out.mkdir(exist_ok=False)
stream=(out/'trace.jsonl').open('w')
import sys
sys.path.insert(0,'/home/qx012/underwater_ws/src/bluerov2/bluerov2_description/scripts')
from autonomous_pick_place import AutonomousPickPlace
rclpy.init(args=['--ros-args','-p','require_bilateral_contact:=true'])
n=AutonomousPickPlace()
n.set_parameters([Parameter('use_sim_time',value=True)])
buffer=Buffer(); listener=TransformListener(buffer,n)
phase='initializing'; joints={}; truth=None; truth_history=deque(maxlen=150); truth_count=0; contact_count=0; heartbeat_count=0; attached=False
last_truth_write=0.; last_empty_write=0.; last_joint_ns=0
result={'status':'running','fixtures':[],'note':'Ground-truth TF fixture placement. Reclose at the measured pre-transport offset, then replay transport and correction without opening. Raw contacts recorded independently.'}
def stamp(msg):return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
def write(data):
    data.update(wall_unix_s=time.time(),phase=phase)
    stream.write(json.dumps(data)+'\n');stream.flush()
def on_joint(msg):
    global joints, last_joint_ns
    joints={name:value for name,value in zip(msg.name,msg.position) if 'alpha5_' in name}
    ns = stamp(msg)
    if phase.endswith('_motion') and ns - last_joint_ns >= 20_000_000:
        last_joint_ns = ns
        write({'kind': 'joint_feedback', 'source_stamp_ns': ns, 'joints': joints})
def on_truth(msg):
    global truth,truth_count,last_truth_write
    p=msg.pose.position;truth=[p.x,p.y,p.z];truth_count+=1
    truth_history.append((msg.header.stamp, truth))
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
joint_names = [f'bluerov2/alpha5_axis_{axis}' for axis in 'bcde']
action = ActionClient(n, FollowJointTrajectory, '/joint_trajectory_controller/follow_joint_trajectory')


def observed_joints_at(trace, stamp):
    row = min(trace, key=lambda sample: abs(sample['received_wall_unix_s'] - stamp))
    if abs(row['received_wall_unix_s'] - stamp) > .15:
        raise RuntimeError('No nearby joint sample at motion endpoint')
    return row


def move(positions, duration, waypoints=None):
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = joint_names
    if waypoints is None:
        waypoints = [(round(duration * 1e9), positions)]
    for ns, values in waypoints:
        point = JointTrajectoryPoint(positions=values)
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(ns, 10**9)
        goal.trajectory.points.append(point)
    write({'kind': 'motion_command', 'waypoints': waypoints, 'duration_sim_s': duration,
           'issued_sim_ns': n.get_clock().now().nanoseconds})
    handle = future(action.send_goal_async(goal))
    if not handle.accepted:
        raise RuntimeError('Fixture trajectory rejected')
    reply = future(handle.get_result_async(), 25)
    if reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code != 0:
        raise RuntimeError('Fixture trajectory failed')


def relative_sample():
    from tf2_ros import TransformException
    until = time.monotonic() + 6.0
    last_error = None
    while time.monotonic() < until:
        spin(.05)
        if len(truth_history) < 6:
            continue
        try:
            latest = buffer.lookup_transform('world', 'bluerov2/alpha5_m1_link', rclpy.time.Time())
            older = [sample for sample in truth_history if
                     sample[0].sec * 10**9 + sample[0].nanosec <= stamp(latest)]
            if not older:
                last_error = f'no truth at or before latest TF at {stamp(latest)}'
                continue
            truth_stamp, center = older[-1]
            truth_ns = truth_stamp.sec * 10**9 + truth_stamp.nanosec
            if abs(stamp(latest) - truth_ns) > 100_000_000:
                last_error = f'latest TF at {stamp(latest)}, closest truth at {truth_ns}'
                continue
            at = rclpy.time.Time.from_msg(truth_stamp)
            tf = buffer.lookup_transform('world', 'bluerov2/alpha5_m1_link', at).transform
            base_tf = buffer.lookup_transform('bluerov2/base_link', 'world', at).transform
        except TransformException as error:
            last_error = str(error)
            continue
        relative_world = [p - getattr(tf.translation, axis) for axis, p in zip('xyz', center)]
        q = tf.rotation
        inverse = Quaternion(x=-q.x, y=-q.y, z=-q.z, w=q.w)
        in_base = [value + getattr(base_tf.translation, axis) for axis, value in zip('xyz', rotated(base_tf.rotation, center))]
        return {'center_in_wrist_m': rotated(inverse, relative_world), 'center_world_m': center,
                'center_in_base_m': in_base, 'goal_error_m': math.dist(in_base, [.55, .2, -.12]),
                'stamp_sim_ns': truth_stamp.sec * 10**9 + truth_stamp.nanosec}
    raise RuntimeError(f'No synchronized target truth and wrist TF: {last_error}')


try:
    spin(2)
    if not action.wait_for_server(timeout_sec=8):
        raise RuntimeError('Trajectory server missing')
    trial14 = base / 'physical_trial14'
    transport, motion = json.loads((trial14 / 'placement_motion.json').read_text())['motions'][:2]
    trace = [row for row in map(json.loads, (trial14 / 'approach/trace.jsonl').open())
             if row['kind'] == 'target' and row.get('arm_and_jaw_positions')]
    first = observed_joints_at(trace, motion['start_wall_unix_s'])['joint_stamp_ns']
    last = observed_joints_at(trace, motion['end_wall_unix_s'])['joint_stamp_ns']
    samples = {row['joint_stamp_ns']: [row['arm_and_jaw_positions'][key] for key in joint_names]
               for row in trace if first <= row['joint_stamp_ns'] <= last}
    waypoints = [(ns - first, values) for ns, values in sorted(samples.items())]
    duration = (last - first) / 1e9
    max_gap = max((b[0] - a[0] for a, b in zip(waypoints, waypoints[1:])), default=0) / 1e9
    if not 1 <= duration <= 10 or len(waypoints) < 20 or not 0 < max_gap <= .15:
        raise RuntimeError(f'Invalid source coverage: {duration=}, {max_gap=}, count={len(waypoints)}')
    start_joints, end_joints = waypoints[0][1], waypoints[-1][1]
    result.update(joint_names=joint_names, start_joints_rad=start_joints, end_joints_rad=end_joints,
                  motion_sim_s=duration, first_source_stamp_ns=first, last_source_stamp_ns=last,
                  source_max_gap_sim_s=max_gap, source_waypoints=len(waypoints))
    (out / 'waypoints.json').write_text(json.dumps(waypoints, indent=2) + '\n')
    transport_first = observed_joints_at(trace, transport['start_wall_unix_s'])['joint_stamp_ns']
    transport_last = observed_joints_at(trace, transport['end_wall_unix_s'])['joint_stamp_ns']
    transport_samples = {row['joint_stamp_ns']: [row['arm_and_jaw_positions'][key] for key in joint_names]
                         for row in trace if transport_first <= row['joint_stamp_ns'] <= transport_last}
    transport_waypoints = [(ns - transport_first, values) for ns, values in sorted(transport_samples.items())]
    transport_duration = (transport_last - transport_first) / 1e9
    transport_gap = max((b[0] - a[0] for a, b in zip(transport_waypoints, transport_waypoints[1:])),
                        default=0) / 1e9
    if not 5 <= transport_duration <= 20 or len(transport_waypoints) < 100 or not 0 < transport_gap <= .15:
        raise RuntimeError(f'Invalid transport source coverage: {transport_duration=}, {transport_gap=}')
    if math.dist(transport_waypoints[-1][1], start_joints) > .01:
        raise RuntimeError('Transport and correction have a discontinuous join')
    result.update(transport_source_waypoints=len(transport_waypoints), transport_duration_sim_s=transport_duration,
                  transport_source_max_gap_sim_s=transport_gap,
                  original_correction_start_offset_m=motion['start_offset_m'])
    (out / 'transport_waypoints.json').write_text(json.dumps(transport_waypoints, indent=2) + '\n')
    offset = transport['start_offset_m']
    request=GetPlanningScene.Request();request.components.components=4
    if call(GetPlanningScene,'/get_planning_scene',request).scene.robot_state.attached_collision_objects:raise RuntimeError('Object already attached')
    for index, scale in enumerate((1.0, .35, .35, 1.0), 1):
        profile = 'full' if scale == 1.0 else 'short'
        phase=f'{index}_prepare';jaw(.35);spin(2)
        row={'fixture': index, 'offset_source_trial': 14, 'profile': profile, 'correction_scale': scale, 'center_in_m1': offset}
        result['fixtures'].append(row)
        req=DeleteEntity.Request();req.entity.name='carry_sphere_test';req.entity.type=Entity.MODEL
        if not call(DeleteEntity,'/world/ocean/remove',req).success:raise RuntimeError('Delete rejected')
        move(transport_waypoints[0][1], 8)
        from tf2_ros import TransformException
        for attempt in range(10):
            spin(.5)
            try:
                tf=buffer.lookup_transform('world','bluerov2/alpha5_m1_link',rclpy.time.Time()).transform
                break
            except TransformException:
                if attempt == 9:
                    raise
        delta=rotated(tf.rotation,offset); p=tf.translation
        xyz=[p.x+delta[0],p.y+delta[1],p.z+delta[2]]
        row['spawn_world_xyz'] = xyz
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
        phase=f'{index}_open';before_heartbeat=heartbeat_count;spin(2)
        row['contact_messages_during_open']=heartbeat_count-before_heartbeat
        phase=f'{index}_closing';before_contacts=contact_count
        try:
            n.close_and_verify_grasp(timeout=4.)
            row['contact_gate_confirmed']=True
        except TimeoutError as exc:
            row['contact_gate_confirmed']=False
            row['contact_gate_rejection']=str(exc)
        spin(1)
        row['after_close'] = relative_sample()
        row['contact_pairs_during_close']=contact_count-before_contacts
        row['joints_after_close']=dict(joints);row['target_after_close']=truth
        if row['contact_gate_confirmed']:
            phase = f'{index}_hold_before_motion'
            spin(1.5)
            row['before_transport'] = relative_sample()
            phase = f'{index}_transport'
            move(transport_waypoints[-1][1], transport_duration, transport_waypoints)
            row['before_motion'] = relative_sample()
            row['transport_shift_m'] = math.dist(row['before_transport']['center_in_wrist_m'],
                                                 row['before_motion']['center_in_wrist_m'])
            row['difference_from_original_correction_start_m'] = math.dist(
                row['before_motion']['center_in_wrist_m'], motion['start_offset_m'])
            phase = f'{index}_motion'
            scaled = [(ns, [start + scale * (position - start) for start, position in zip(start_joints, values)])
                      for ns, values in waypoints]
            move(scaled[-1][1], duration, scaled)
            spin(1.5)
            row['after_motion'] = relative_sample()
            row['base_error_change_m'] = row['after_motion']['goal_error_m'] - row['before_motion']['goal_error_m']
            row['stationary_shift_m'] = math.dist(row['after_close']['center_in_wrist_m'],
                                                  row['before_transport']['center_in_wrist_m'])
            row['motion_shift_m'] = math.dist(row['before_motion']['center_in_wrist_m'],
                                             row['after_motion']['center_in_wrist_m'])
        phase=f'{index}_reopen';jaw(.35);spin(2)
        row['target_after_reopen']=truth
        print(json.dumps(row),flush=True)
    if heartbeat_count==0:raise RuntimeError('No contact sensor messages; no negative result can be inferred')
    result.update(status='completed',contact_pair_count=contact_count,contact_message_count=heartbeat_count)
except BaseException as exc:
    result.update(status='failed',failure=str(exc));raise
finally:
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    stream.close();n.destroy_node();rclpy.shutdown()
