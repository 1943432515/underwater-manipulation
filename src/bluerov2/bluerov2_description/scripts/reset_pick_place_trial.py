#!/usr/bin/env python3
import time
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from ros_gz_interfaces.msg import Entity
from sensor_msgs.msg import JointState
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.srv import GetPlanningScene
rclpy.init()
n = rclpy.create_node('reset_pick_place_trial')
latest = None
def on_joint(msg):
    global latest
    latest = dict(zip(msg.name,msg.position))
sub = n.create_subscription(JointState,'/bluerov2/joint_states',on_joint,10)
def call(client, request):
    if not client.wait_for_service(timeout_sec=8): raise RuntimeError('Service unavailable')
    f = client.call_async(request)
    rclpy.spin_until_future_complete(n,f,timeout_sec=12)
    if not f.done() or f.result() is None: raise RuntimeError('Service response missing')
    return f.result()
try:
    q = GetPlanningScene.Request()
    q.components.components = 4
    scene = call(n.create_client(GetPlanningScene,'/get_planning_scene'),q).scene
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
    if not call(n.create_client(DeleteEntity,'/world/ocean/remove'),req).success: raise RuntimeError('Remove failed')
    req=SpawnEntity.Request()
    fac=req.entity_factory
    fac.name='carry_sphere_test'
    fac.sdf_filename=get_package_share_directory('bluerov2_description')+'/models/carry_sphere_test/model.sdf'
    fac.relative_to='world'
    fac.pose.position.x=1.54
    fac.pose.position.y=.05
    fac.pose.position.z=-1.15
    fac.pose.orientation.w=1.
    if not call(n.create_client(SpawnEntity,'/world/ocean/create'),req).success: raise RuntimeError('Spawn failed')
    print('RESET_OK arm=[0,3,-1.57,.01] target_world=[1.54,.05,-1.15] respawned with zero initial velocity',flush=True)
finally:
    n.destroy_node()
    rclpy.shutdown()

