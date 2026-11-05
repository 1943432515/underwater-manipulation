import copy
import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
from geometry_msgs.msg import PoseStamped,Transform
from sensor_msgs.msg import JointState
from moveit_msgs.msg import RobotState
spec=importlib.util.spec_from_file_location('mission',Path(__file__).resolve().parents[1]/'scripts/autonomous_pick_place.py')
m=importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
state=RobotState()
state.joint_state.name=['bluerov2/alpha5_axis_'+v for v in 'bcde']
state.joint_state.position=[1.,2.,3.,4.]
fks=[]
for x in [.57,.55]:
    pose=PoseStamped()
    pose.pose.position.x=x
    pose.pose.position.y=.2
    pose.pose.position.z=-.33
    pose.pose.orientation.w=1.
    fks.append(NS(error_code=NS(val=1),pose_stamped=[pose]))
n=NS(latest_joint_state=copy.deepcopy(state.joint_state),ik_client=Mock(),fk_client=Mock(),
     get_parameter=lambda name:NS(value='alpha5_grasp'),grasp_center_link='center',
     apply_wrist_roll_seed=Mock(),enforce_wrist_roll=Mock(),planning_frame='base',
     rotate_vector_xyzw=m.AutonomousPickPlace.rotate_vector_xyzw,position_tolerance=.006,
     ik_joint_tolerance=.01,get_logger=lambda:Mock())
responses=iter(fks)
def future(f,timeout,label):
    if label=='placement IK': return NS(error_code=NS(val=1),solution=copy.deepcopy(state))
    return next(responses)
n.spin_future=future
constraints=m.AutonomousPickPlace.point_goal_joint_constraints(n,'parent',[.55,.2,-.12],[0.,0.,.21])
assert len(constraints.joint_constraints)==4
assert all(c.tolerance_above <= .002 and c.tolerance_below <= .002 for c in constraints.joint_constraints)
assert n.ik_client.call_async.call_count==2
second=n.ik_client.call_async.call_args_list[1].args[0].ik_request.pose_stamped.pose.position
assert abs(second.x-.53)<1e-9,second
# The release gate must reject a center outside tolerance.
tf=Transform()
tf.rotation.w=1.
tf.translation.x=.55
tf.translation.y=.2
tf.translation.z=-.33
n.tf_buffer=NS(lookup_transform=lambda *args:NS(transform=tf))
n.place_position=[.55,.2,-.12]
n.placement_center=lambda link,offset:m.AutonomousPickPlace.placement_center(n,link,offset)
with patch.object(m.rclpy,'ok',return_value=True),patch.object(m.rclpy,'spin_once'):
    m.AutonomousPickPlace.verify_placement_center(n,'parent',[0.,0.,.21])
tf.translation.x=.65
with patch.object(m.rclpy,'ok',return_value=True),patch.object(m.rclpy,'spin_once'),patch.object(m.time,'monotonic',side_effect=[0.,0.,4.]):
    try:
        m.AutonomousPickPlace.verify_placement_center(n,'parent',[0.,0.,.21])
    except RuntimeError:
        pass
    else:
        raise AssertionError('Out-of-tolerance release gate accepted')
print('PASS: actual-center correction produces joint goals; executed-center release gate rejects mismatch')
