import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
spec=importlib.util.spec_from_file_location('scene',Path(__file__).resolve().parents[1]/'scripts/target_scene_object.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
pending=Mock();pending.done.return_value=False
pending.result.return_value=NS(success=True)
n=NS(scene_epoch=0,payload_owned=False,object_attached=False,pending_collision_object=object(),last_pose_key='old',last_detection_time=1,
     pending_owner_ack=None,inflight_scene_updates=[pending],scene_write_failed=False,owner_state_pub=Mock(),get_clock=lambda:NS(now=lambda:NS(nanoseconds=123)))
n.publish_owner_ack=lambda:m.TargetSceneObject.publish_owner_ack(n)
m.TargetSceneObject.on_command(n,String(data='claim_payload:test1'))
assert n.payload_owned and n.scene_epoch==1 and n.pending_collision_object is None
n.owner_state_pub.publish.assert_not_called()
stale=Mock()
m.TargetSceneObject.on_current_acm(n,stale,Mock(),0)
stale.result.assert_not_called()
pending.done.return_value=True
n.publish_owner_ack()
assert n.owner_state_pub.publish.call_args.args[0].data=='payload_owned:test1'
n.owner_state_pub.publish.reset_mock()
m.TargetSceneObject.on_command(n,String(data='release_payload:test2'))
assert not n.payload_owned and n.detached_at_ns==123 and n.scene_epoch==2
assert n.owner_state_pub.publish.call_args.args[0].data=='perception_owned:test2'
stale.result.assert_not_called()
n.owner_state_pub.publish.reset_mock();n.scene_write_failed=True
m.TargetSceneObject.on_command(n,String(data='claim_payload:test3'))
n.owner_state_pub.publish.assert_not_called()
print('PASS: ownership waits for writes, fences old callbacks, acknowledges exact token, rejects unknown writes and marks release image boundary')
