import importlib.util
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
from geometry_msgs.msg import PoseStamped, Transform
from pathlib import Path
path = Path(__file__).resolve().parents[1] / 'scripts' / 'autonomous_pick_place.py'
spec = importlib.util.spec_from_file_location('mission', path)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

def fake_node():
    pose = PoseStamped()
    pose.header.frame_id = 'camera'
    pose.pose.position.z = .21
    tf = Transform()
    tf.rotation.w = 1.
    clock = Mock()
    clock.now.side_effect = [NS(nanoseconds=10_000_000_000)] + [NS(nanoseconds=11_000_000_000)] * 100000
    return NS(get_clock=lambda: clock, detection_generation=0, latest_detection=pose,
              planning_frame='base', parent_link='gripper', grasp_offset=[0., 0., .21],
              tf_buffer=NS(transform=Mock(return_value=pose), lookup_transform=Mock(return_value=NS(transform=tf))),
              rotate_vector_xyzw=m.AutonomousPickPlace.rotate_vector_xyzw, get_logger=lambda: Mock())

node = fake_node()
stamps = iter([9, 10, 12, 11])
seen = []
def spin(*args, **kwargs):
    stamp = next(stamps)
    seen.append(stamp)
    node.latest_detection.header.stamp.sec = stamp
    node.detection_generation += 1
with patch.object(m.rclpy, 'ok', return_value=True), patch.object(m.rclpy, 'spin_once', side_effect=spin):
    result = m.AutonomousPickPlace.verify_grasp_alignment(node, 0)
assert seen == [9, 10, 12, 11], seen
assert result[-1] == 0., result
print('PASS: old, equal-to-motion and future image stamps rejected; post-motion image accepted')
node = fake_node()
def stale_spin(*args, **kwargs):
    node.latest_detection.header.stamp.sec = 9
    node.detection_generation += 1
with patch.object(m.rclpy, 'ok', return_value=True), patch.object(m.rclpy, 'spin_once', side_effect=stale_spin):
    try:
        m.AutonomousPickPlace.verify_grasp_alignment(node, 0, timeout=.01)
    except TimeoutError:
        pass
    else:
        raise AssertionError('Stale stream accepted')
node.tf_buffer.transform.assert_not_called()
print('PASS: repeated stale detections time out before alignment can approve attach')


# Initial planning must preserve the image timestamp and reject old estimates.
node = fake_node()
node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=11_000_000_000))
node.max_detection_age = 1.0
node.detection_is_fresh = lambda msg: m.AutonomousPickPlace.detection_is_fresh(node, msg)
for stamp, expected in [(0, False), (9, False), (10, True), (11, True), (12, False)]:
    node.latest_detection.header.stamp.sec = stamp
    assert node.detection_is_fresh(node.latest_detection) == expected
node.latest_detection.header.stamp.sec = 10
m.AutonomousPickPlace.get_target_in_planning_frame(node)
assert node.tf_buffer.transform.call_args.args[0].header.stamp.sec == 10
assert node.latest_detection.header.stamp.sec == 10
node.tf_buffer.transform.reset_mock()
node.latest_detection.header.stamp.sec = 9
try:
    m.AutonomousPickPlace.get_target_in_planning_frame(node)
except RuntimeError:
    pass
else:
    raise AssertionError('Initial planning accepted stale image')
node.tf_buffer.transform.assert_not_called()
print('PASS: initial planning preserves image capture time and rejects stale data')


# A newly received image can outrun TF after the readiness check. Service TF
# callbacks without replacing its timestamp or starving the single executor.
node = fake_node()
node.max_detection_age = 1.0
node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=11_000_000_000))
node.detection_is_fresh = lambda msg: m.AutonomousPickPlace.detection_is_fresh(node, msg)
node.latest_detection.header.stamp.sec = 10
frozen = node.latest_detection
node.tf_buffer.transform.side_effect = [m.TransformException('future'), frozen]
def catch_up(*args, **kwargs):
    node.latest_detection = PoseStamped()
    node.latest_detection.header.stamp.sec = 11
with patch.object(m.rclpy, 'ok', return_value=True), patch.object(m.rclpy, 'spin_once', side_effect=catch_up) as spin:
    m.AutonomousPickPlace.get_target_in_planning_frame(node)
    spin.assert_called_once()
assert all(call.args[0].header.stamp.sec == 10 for call in node.tf_buffer.transform.call_args_list)
assert all(call.kwargs['timeout'].nanoseconds == 0 for call in node.tf_buffer.transform.call_args_list)
print('PASS: TF catch-up spins callbacks and preserves the selected image timestamp')
node.tf_buffer.transform.reset_mock()
node.tf_buffer.transform.side_effect = m.TransformException('future')
node.latest_detection = frozen
def expire(*args, **kwargs):
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=12_000_000_001))
with patch.object(m.rclpy, 'ok', return_value=True), patch.object(m.rclpy, 'spin_once', side_effect=expire):
    try:
        m.AutonomousPickPlace.get_target_in_planning_frame(node)
    except RuntimeError as exc:
        assert 'became stale' in str(exc)
    else:
        raise AssertionError('Expired image accepted during TF catch-up')
assert node.tf_buffer.transform.call_count == 1
print('PASS: image aging during TF catch-up fails closed')
