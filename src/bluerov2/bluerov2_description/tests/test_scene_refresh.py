import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
from geometry_msgs.msg import PoseStamped
spec=importlib.util.spec_from_file_location('scene',Path(__file__).resolve().parents[1]/'scripts/target_scene_object.py')
m=importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
p=PoseStamped()
p.header.frame_id='camera'
p.pose.position.x=.5
p.pose.orientation.w=1.
n=NS(payload_owned=False,object_attached=False,detached_at_ns=None,tf_buffer=NS(transform=Mock(return_value=p)),
     planning_frame='world',last_pose_key=(.5,0.,0.),pose_update_threshold=.005,
     scene_refresh_period=2.,last_scene_refresh_wall=100.,get_clock=lambda:Mock(),
     radius=.015,object_id='target',apply_collision_object=Mock())
with patch.object(m.time,'monotonic',return_value=101.):
    m.TargetSceneObject.on_pose(n,p)
n.apply_collision_object.assert_not_called()
with patch.object(m.time,'monotonic',return_value=103.):
    m.TargetSceneObject.on_pose(n,p)
n.apply_collision_object.assert_called_once()
assert n.last_scene_refresh_wall==103.
n.apply_collision_object.reset_mock()
n.object_attached=True
with patch.object(m.time,'monotonic',return_value=106.):
    m.TargetSceneObject.on_pose(n,p)
n.apply_collision_object.assert_not_called()
print('PASS: unchanged pose deduplicated briefly, refreshed periodically, suppressed while attached')
