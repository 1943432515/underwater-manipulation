"""Compare MoveIt's current jaw positions with independently bridged joint states."""
import json
import time

from moveit_msgs.srv import GetPlanningScene
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def check():
    rclpy.init(args=[])
    node = rclpy.create_node('jaw_state_crosscheck')
    client = node.create_client(GetPlanningScene, '/get_planning_scene')
    latest = None

    def receive(message):
        nonlocal latest
        latest = message

    node.create_subscription(JointState, '/bluerov2/joint_states', receive, qos_profile_sensor_data)
    try:
        if not client.wait_for_service(timeout_sec=8):
            raise RuntimeError('Planning scene service unavailable')
        end = time.monotonic() + 8
        while latest is None and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        if latest is None:
            raise RuntimeError('Joint feedback unavailable')
        request = GetPlanningScene.Request()
        request.components.components = request.components.ROBOT_STATE
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=8)
        if not future.done() or future.result() is None:
            raise RuntimeError('Planning scene response missing')
        state = future.result().scene.robot_state.joint_state
        actual = dict(zip(latest.name, latest.position))
        model = dict(zip(state.name, state.position))
        return {name: {'joint_feedback': actual.get(name), 'moveit_current_state': model.get(name)}
                for name in ('bluerov2/alpha5_rs1_130_joint', 'bluerov2/alpha5_rs1_139_joint', 'bluerov2/alpha5_axis_a')}
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    print(json.dumps(check(), indent=2))
