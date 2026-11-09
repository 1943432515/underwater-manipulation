"""Exercise the opt-in trajectory JSONL writer without Gazebo or MoveIt nodes."""
import json
import os
from pathlib import Path
import sys
import tempfile

import rclpy
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, PlanningScene
from trajectory_msgs.msg import JointTrajectoryPoint

package = Path(os.environ.get('BLUEROV2_PACKAGE', Path(__file__).resolve().parents[2]))
scripts = package / 'scripts'
sys.path.insert(0, str(scripts))
from autonomous_pick_place import AutonomousPickPlace  # noqa: E402

with tempfile.TemporaryDirectory(prefix='trajectory-evidence-') as temporary:
    path = Path(temporary) / 'motion.jsonl'
    rclpy.init(args=['--ros-args', '-p', f'trajectory_record_path:={path}'])
    node = AutonomousPickPlace()
    try:
        request = MoveGroup.Goal()
        request.request.group_name = 'alpha5'
        scene = PlanningScene()
        scene.world.collision_objects = [CollisionObject(id='carry_sphere_test')]
        result = MoveGroup.Result()
        result.error_code.val = 1
        result.planned_trajectory.joint_trajectory.joint_names = ['bluerov2/alpha5_axis_e']
        result.planned_trajectory.joint_trajectory.points = [
            JointTrajectoryPoint(positions=[0.25])]
        node.record_motion_event('move_group_request', 'fixture', 1,
                                 request=request, scene=scene)
        node.record_motion_event('move_group_result', 'fixture', 1,
                                 result=result)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert len(rows) == 2
    assert rows[0]['scene']['world']['collision_objects'][0]['id'] == 'carry_sphere_test'
    assert rows[0]['request']['request']['group_name'] == 'alpha5'
    assert rows[1]['result']['error_code']['val'] == 1
    assert rows[1]['result']['planned_trajectory']['joint_trajectory']['points'][0]['positions'] == [0.25]
    print('PASS: request, planning scene and complete trajectory are JSONL records')
