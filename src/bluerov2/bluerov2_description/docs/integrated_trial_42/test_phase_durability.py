"""Exercise actual phase QoS expressions with publishers and late ROS subscribers."""
import ast
import argparse
from pathlib import Path
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--package', type=Path, required=True)
parser.add_argument('--observers', type=Path, default=Path(__file__).resolve().parent)
args = parser.parse_args()
base = args.observers
package = args.package
topic = '/bluerov2/manipulation_phase'
observers = ('record_camera_world_accuracy.py', 'record_vehicle_hold.py',
             'record_physical_contacts_normals.py', 'record_physical_truth_window.py',
             'record_release_source_truth.py')


def qos_expression(path, method, topic_arg):
    module = ast.parse(path.read_text())
    calls = [node for node in ast.walk(module) if isinstance(node, ast.Call)
             and isinstance(node.func, ast.Attribute) and node.func.attr == method
             and len(node.args) > topic_arg and isinstance(node.args[1], ast.Constant)
             and node.args[1].value == topic]
    assert len(calls) == 1, path
    return eval(compile(ast.Expression(calls[0].args[topic_arg]), str(path), 'eval'),
                {'QoSProfile': QoSProfile, 'DurabilityPolicy': DurabilityPolicy})


rclpy.init(args=[])
executor = SingleThreadedExecutor()
publisher_node = rclpy.create_node('phase_durability_publisher_test')
executor.add_node(publisher_node)
publisher = publisher_node.create_publisher(
    String, topic, qos_expression(package / 'scripts/autonomous_pick_place.py', 'create_publisher', 2))
listeners = []
received = {name: [] for name in observers}


def wait_for(predicate):
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=.05)
        if predicate():
            return
    raise AssertionError(received)


try:
    publisher.publish(String(data='approach_started'))
    # Subscribe after the message was published, with each observer's actual QoS.
    for index, name in enumerate(observers):
        listener = rclpy.create_node(f'phase_late_observer_{index}')
        listener.create_subscription(
            String, topic, lambda message, name=name: received[name].append(message.data),
            qos_expression(base / name, 'create_subscription', 3))
        executor.add_node(listener)
        listeners.append(listener)
    wait_for(lambda: all(values == ['approach_started'] for values in received.values()))
    legacy = []
    listener = rclpy.create_node('phase_legacy_volatile_observer')
    listener.create_subscription(String, topic, lambda message: legacy.append(message.data), 10)
    executor.add_node(listener)
    listeners.append(listener)
    wait_for(lambda: publisher.get_subscription_count() == len(observers) + 1)
    publisher.publish(String(data='visual_lock_acquired'))
    wait_for(lambda: all(values == ['approach_started', 'visual_lock_acquired']
                        for values in received.values()) and legacy == ['visual_lock_acquired'])
    print('PASS: five late observers receive retained phase; existing volatile subscriber receives new phases')
finally:
    for listener in listeners:
        executor.remove_node(listener)
        listener.destroy_node()
    executor.remove_node(publisher_node)
    publisher_node.destroy_node()
    executor.shutdown()
    rclpy.shutdown()
