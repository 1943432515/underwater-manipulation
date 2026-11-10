#!/usr/bin/env python3
import time
import math
import re
import subprocess
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from ros_gz_interfaces.msg import Entity
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.qos import qos_profile_sensor_data
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.srv import GetPlanningScene
rclpy.init()
n = rclpy.create_node('reset_pick_place_trial')
n.set_parameters([Parameter('use_sim_time',value=True)])
target_world = list(n.declare_parameter('target_world_xyz',[1.54,.05,-1.15]).value)
if len(target_world) != 3 or not all(math.isfinite(v) for v in target_world):
    n.destroy_node()
    rclpy.shutdown()
    raise ValueError('target_world_xyz must contain three finite coordinates')
latest = None
latest_truth = None
latest_detection = None
truth_generation = 0
def on_truth(msg):
    global latest_truth, truth_generation
    latest_truth = msg
    truth_generation += 1
def on_detection(msg):
    global latest_detection
    latest_detection = msg
truth_sub = n.create_subscription(Pose,'/bluerov2/target_pose_gt',on_truth,qos_profile_sensor_data)
detection_sub = n.create_subscription(PoseStamped,'/bluerov2/detected_object_pose',on_detection,10)
def model_present():
    result = subprocess.run(['gz','model','--list'],capture_output=True,text=True,timeout=10)
    if result.returncode != 0:
        raise RuntimeError('Gazebo model query failed')
    names = set(re.findall(r'^\s*-\s+(\S+)\s*$',result.stdout,re.MULTILINE))
    if 'bluerov2' not in names:
        raise RuntimeError('Gazebo partition/world mismatch: bluerov2 absent; check GZ_PARTITION')
    return 'carry_sphere_test' in names
def wait_model(expected):
    deadline=time.monotonic()+15
    while time.monotonic()<deadline:
        if model_present() == expected:
            return
        rclpy.spin_once(n,timeout_sec=.1)
    raise RuntimeError('Target model did not reach expected existence state')

def on_joint(msg):
    global latest
    latest = dict(zip(msg.name,msg.position))
sub = n.create_subscription(JointState,'/bluerov2/joint_states',on_joint,10)
def call(client, request, *, attempts=1, response_timeout=12):
    if not client.wait_for_service(timeout_sec=8):
        raise RuntimeError('Service unavailable')
    for attempt in range(attempts):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(n, future, timeout_sec=response_timeout)
        if future.done() and future.result() is not None:
            return future.result()
        future.cancel()
        if attempt + 1 < attempts:
            n.get_logger().warning('Reset scene query had no response; retrying read-only request')
    raise RuntimeError('Service response missing')


try:
    q = GetPlanningScene.Request()
    q.components.components = q.components.ROBOT_STATE_ATTACHED_OBJECTS
    scene_client = n.create_client(GetPlanningScene, '/get_planning_scene')
    scene = call(scene_client, q, attempts=3, response_timeout=4).scene
    if scene.robot_state.attached_collision_objects: raise RuntimeError('Cannot reset while object attached')
    pc = AsyncParameterClient(n,'/bluerov2/pose_and_arm_hold')
    if not pc.wait_for_services(timeout_sec=8): raise RuntimeError('Hold parameters unavailable')
    target=[0.,3.,-1.57,.01]
    f=pc.set_parameters([Parameter('jaw_angle',value=0.)])
    rclpy.spin_until_future_complete(n,f,timeout_sec=10)
    if not f.done() or not all(r.successful for r in f.result().results): raise RuntimeError('Jaw reset rejected')
    names=['bluerov2/alpha5_axis_'+s for s in ['b','c','d','e']]
    action=ActionClient(n,FollowJointTrajectory,'/joint_trajectory_controller/follow_joint_trajectory')
    if not action.wait_for_server(timeout_sec=8): raise RuntimeError('Trajectory action unavailable')
    goal=FollowJointTrajectory.Goal()
    goal.trajectory.joint_names=names
    point=JointTrajectoryPoint()
    point.positions=target
    point.time_from_start.sec=10
    goal.trajectory.points=[point]
    f=action.send_goal_async(goal)
    rclpy.spin_until_future_complete(n,f,timeout_sec=10)
    if not f.done() or f.result() is None or not f.result().accepted: raise RuntimeError('Reset goal rejected')
    handle=f.result()
    f=handle.get_result_async()
    rclpy.spin_until_future_complete(n,f,timeout_sec=90)
    if not f.done():
        cancel=handle.cancel_goal_async()
        rclpy.spin_until_future_complete(n,cancel,timeout_sec=5)
        raise RuntimeError('Reset action timed out; cancellation requested')
    if f.result().status!=4 or f.result().result.error_code!=0: raise RuntimeError('Reset action did not succeed')
    deadline=time.monotonic()+10
    while time.monotonic()<deadline:
        rclpy.spin_once(n,timeout_sec=.1)
        if latest and all(k in latest and abs(latest[k]-v)<.04 for k,v in zip(names,target)): break
    else: raise RuntimeError('Arm reset did not converge')
    req=DeleteEntity.Request()
    req.entity.name='carry_sphere_test'
    req.entity.type=Entity.MODEL
    if model_present():
        if not call(n.create_client(DeleteEntity,'/world/ocean/remove'),req).success: raise RuntimeError('Remove failed')
        wait_model(False)
    req=SpawnEntity.Request()
    fac=req.entity_factory
    fac.name='carry_sphere_test'
    fac.sdf_filename=get_package_share_directory('bluerov2_description')+'/models/carry_sphere_test/model.sdf'
    fac.relative_to='world'
    fac.pose.position.x,fac.pose.position.y,fac.pose.position.z=target_world
    fac.pose.orientation.w=1.
    before_truth = truth_generation
    spawned_at_ns = n.get_clock().now().nanoseconds
    if not call(n.create_client(SpawnEntity,'/world/ocean/create'),req).success: raise RuntimeError('Spawn failed')
    wait_model(True)
    deadline=time.monotonic()+15
    while time.monotonic()<deadline:
        rclpy.spin_once(n,timeout_sec=.1)
        if truth_generation <= before_truth or latest_truth is None or latest_detection is None:
            continue
        p=latest_truth.position
        truth_near_spawn=sum((v-t)**2 for v,t in zip((p.x,p.y,p.z),target_world)) < .03**2
        stamp=latest_detection.header.stamp
        detected_at_ns=stamp.sec*1000000000+stamp.nanosec
        age_ns=n.get_clock().now().nanoseconds-detected_at_ns
        if truth_near_spawn and spawned_at_ns < detected_at_ns and 0 <= age_ns <= 1000000000:
            break
    else:
        raise RuntimeError('Respawn not verified by fresh nearby truth and vision')
    print(f'RESET_OK arm=[0,3,-1.57,.01] target_world={target_world} respawned and verified with fresh truth and vision',flush=True)
finally:
    n.destroy_node()
    rclpy.shutdown()
