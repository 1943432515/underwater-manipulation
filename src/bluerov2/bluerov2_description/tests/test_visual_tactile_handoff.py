import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
from geometry_msgs.msg import PoseStamped,Transform
root=Path(__file__).resolve().parents[1];sys.path.insert(0,str(root/'scripts'))
spec=importlib.util.spec_from_file_location('mission',root/'scripts/autonomous_pick_place.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
node=NS(latest_detection=None,max_detection_age=1.,get_clock=lambda:NS(now=lambda:NS(nanoseconds=20_300_000_000)),
        tf_buffer=Mock())
node.detection_is_fresh=lambda msg:m.AutonomousPickPlace.detection_is_fresh(node,msg)
stamps=iter([(19,0),(21,0),(20,100_000_000),(20,200_000_000)])
def spin(*args,**kwargs):
    sec,nsec=next(stamps);p=PoseStamped();p.header.frame_id='camera';p.header.stamp.sec=sec;p.header.stamp.nanosec=nsec
    node.latest_detection=p
world=PoseStamped();world.header.frame_id='world'
node.tf_buffer.transform.side_effect=[m.TransformException('future'),world]
with patch.object(m.rclpy,'ok',return_value=True),patch.object(m.rclpy,'spin_once',side_effect=spin):
    locked=m.AutonomousPickPlace.capture_world_detection(node,after_ns=20_000_000_000)
assert locked.header.frame_id=='world' and locked.header.stamp.nanosec==100_000_000
assert all(v.args[0].header.stamp.sec==20 and v.args[0].header.stamp.nanosec==100_000_000 for v in node.tf_buffer.transform.call_args_list)
assert all(v.kwargs['timeout'].nanoseconds==0 for v in node.tf_buffer.transform.call_args_list)
node.visual_lock=locked;node.visual_lock_max_age=45.
node.visual_lock_remaining_seconds = lambda: m.AutonomousPickPlace.visual_lock_remaining_seconds(node)
node.visual_lock_confirmed_ns=20_100_000_000
node.tf_buffer.transform.side_effect=None;node.tf_buffer.transform.return_value=world
m.AutonomousPickPlace.locked_target_in_frame(node,'base')
assert node.tf_buffer.transform.call_args.args[0].header.stamp.sec==0
assert node.visual_lock.header.stamp.sec==20 # Latest-time prediction never rewrites capture provenance.
for now in [19_000_000_000,66_000_000_000]:
    node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=now))
    node.tf_buffer.transform.reset_mock()
    try:m.AutonomousPickPlace.locked_target_in_frame(node,'base')
    except RuntimeError:pass
    else:raise AssertionError('Unbounded or future lock accepted')
    node.tf_buffer.transform.assert_not_called()
node.visual_lock=None
try:m.AutonomousPickPlace.locked_target_in_frame(node,'base')
except RuntimeError:pass
else:raise AssertionError('Missing lock accepted')
tf=Transform();tf.translation.x=1.;tf.rotation.w=1.
target=PoseStamped();target.pose.position.x=1.;target.pose.position.z=.185
n=NS(require_physical_contact=Mock(),locked_target_in_frame=Mock(return_value=target),planning_frame='base',parent_link='wrist',
     tf_buffer=NS(lookup_transform=Mock(return_value=NS(transform=tf))),grasp_offset=[0.,0.,.185],
     rotate_vector_xyzw=m.AutonomousPickPlace.rotate_vector_xyzw,get_logger=lambda:Mock())
assert m.AutonomousPickPlace.predict_locked_alignment(n)[-1]<1e-12
n.require_physical_contact.assert_called_once()
print('PASS: pregrasp lock rejects stale/future/pre-motion images, retains capture-time TF during catch-up, bounds prediction age and preserves provenance; predicted alignment remains distinct from contact confirmation')

initial=PoseStamped();initial.header.stamp.sec=1;initial.pose.position.x=.55
observation=PoseStamped();observation.header.stamp.sec=20;observation.pose.position.x=.556
node.get_logger=lambda:Mock()
m.AutonomousPickPlace.confirm_stationary_visual_lock(node,initial,observation)
assert node.visual_lock.pose.position.x==.55 and node.visual_lock.header.stamp.sec==1
assert node.visual_lock_confirmed_ns==20_000_000_000
observation.pose.position.x=.57
try:m.AutonomousPickPlace.confirm_stationary_visual_lock(node,initial,observation)
except RuntimeError:pass
else:raise AssertionError('Shifted target accepted as stationary')
print('PASS: pregrasp confirmation preserves clear initial geometry and rejects large target displacement')

from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

budget_node = NS(visual_lock_remaining_seconds=lambda: 44., get_logger=lambda: Mock())
trajectory = RobotTrajectory()
point = JointTrajectoryPoint()
trajectory.joint_trajectory.points = [point]
point.time_from_start.sec = 48
assert not m.AutonomousPickPlace.approach_plan_fits(budget_node, trajectory, 'grasp')
point.time_from_start.sec = 18
assert m.AutonomousPickPlace.approach_plan_fits(budget_node, trajectory, 'grasp')
budget_node.visual_lock_remaining_seconds = lambda: 2.
point.time_from_start.sec = 1
assert m.AutonomousPickPlace.approach_plan_fits(budget_node, trajectory, 'grasp_alignment_1')
point.time_from_start.nanosec = 1
assert not m.AutonomousPickPlace.approach_plan_fits(budget_node, trajectory, 'grasp_alignment_1')
print('PASS: overlong approach is rejected and corrective motion uses current lock budget')


from moveit_msgs.msg import Constraints

def planned(seconds):
    trajectory = RobotTrajectory()
    point = JointTrajectoryPoint()
    point.time_from_start.sec = seconds
    trajectory.joint_trajectory.points = [point]
    return NS(error_code=NS(val=1), planned_trajectory=trajectory)


too_long, usable = planned(48), planned(18)
sent = []
stub = NS(transport_mode='physical_contact', move_group=Mock(), execute_trajectory=Mock(),
          latest_joint_state=None, planning_time=5., velocity_scaling=.1, acceleration_scaling=.1,
          planning_frame='base', constrain_physical_wrist_path=Mock(), make_constraints=lambda *a, **kw: Constraints(),
          get_logger=lambda: Mock(), planning_retries=1, visual_lock_remaining_seconds=lambda: 44.)
stub.approach_plan_fits = lambda trajectory, label: m.AutonomousPickPlace.approach_plan_fits(stub, trajectory, label)
stub.planning_retries = 2
replies = iter([NS(error_code=NS(val=99999)), too_long, usable, NS(error_code=NS(val=1))])


def run_action(client, request, label):
    sent.append((client, request.planning_options.plan_only if client is stub.move_group else request.trajectory))
    return next(replies)


stub.run_motion_action = run_action
with patch.object(m.rclpy, "spin_once"):
    m.AutonomousPickPlace.move_to(stub, 'grasp', 'contact_center', [0., 0., 0.])
assert sent == [(stub.move_group, True)] * 3 + [(stub.execute_trajectory, usable.planned_trajectory)]
sent.clear()
stub.transport_mode = 'logical_attach'
replies = iter([NS(error_code=NS(val=99999))])
try:
    m.AutonomousPickPlace.move_to(stub, 'grasp', 'contact_center', [0., 0., 0.])
except RuntimeError as exc:
    assert '99999' in str(exc)
    assert sent == [(stub.move_group, False)]
else:
    raise AssertionError('Generic failure was retried on a plan-and-execute action')
print('PASS: generic failure retries only on a plan-only approach')
print('PASS: an overlong plan is discarded before dispatch and only the fitting replan executes')

from moveit_msgs.msg import RobotState
from sensor_msgs.msg import JointState

state = RobotState()
state.joint_state = JointState(name=[f'bluerov2/alpha5_axis_{axis}' for axis in 'bcde'], position=[0.] * 4)
stub.latest_joint_state = state.joint_state
stub.ik_client = Mock()
stub.ik_wrist_roll_seed = 0.
stub.ik_joint_tolerance = .01
stub.get_parameter = Mock(return_value=NS(value='alpha5_contact'))
stub.apply_wrist_roll_seed = Mock()
stub.spin_future = Mock(return_value=NS(error_code=NS(val=1), solution=state))
stub.enforce_wrist_roll = Mock()
for mode, label, expected in [('physical_contact', 'grasp_alignment_2', .003),
                              ('physical_contact', 'grasp', .01),
                              ('logical_attach', 'grasp_alignment_2', .01)]:
    stub.transport_mode = mode
    requests = []

    def capture(client, request, label):
        if client is stub.move_group:
            requests.append(request)
            return usable
        return NS(error_code=NS(val=1))

    stub.run_motion_action = capture
    m.AutonomousPickPlace.move_to(stub, label, 'contact_center', [0., 0., 0.], [0., 0., 0., 1.])
    goal = requests[0].request.goal_constraints[0]
    assert len(goal.joint_constraints) == 4
    assert all(joint.tolerance_above == joint.tolerance_below == expected for joint in goal.joint_constraints)
print('PASS: only physical grasp alignment tightens the MoveIt joint target window')

pregrasp = NS(grasp_center_link='contact_center', get_logger=lambda: Mock(),
              move_to=Mock(side_effect=[m.NoCollisionFreeIK('first'), m.InvalidWristGoal('second'), None]))
m.AutonomousPickPlace.move_physical_pregrasp(pregrasp, [.4, .05, -.1], [0., 0., 0., 1.], [1., 0., 0.])
goals = [entry.args[2] for entry in pregrasp.move_to.call_args_list]
assert len(goals) == 3 and all(p[1:] == [.05, -.1] for p in goals)
assert all(abs(p[0] - expected) < 1e-12 for p, expected in zip(goals, (.4, .385, .37)))
pregrasp.move_to.reset_mock()
pregrasp.move_to.side_effect = TimeoutError('execution timeout')
try:
    m.AutonomousPickPlace.move_physical_pregrasp(pregrasp, [.4, .05, -.1], [0., 0., 0., 1.], [1., 0., 0.])
except TimeoutError:
    pregrasp.move_to.assert_called_once()
else:
    raise AssertionError('An execution failure triggered a pregrasp fallback')
print('PASS: pregrasp only backs away after pre-execution goal rejection and preserves the view offset')
