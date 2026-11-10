"""Verify brief phase events are recorded independently of 100 ms pose samples."""
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


def wait_for(predicate, seconds=8):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(.02)
    raise AssertionError('Timed out waiting for phase event evidence')


rclpy.init(args=[])
node = rclpy.create_node('vehicle_phase_event_test_publisher')
publisher = node.create_publisher(
    String, '/bluerov2/manipulation_phase',
    QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
try:
    with TemporaryDirectory() as temporary:
        root = Path(temporary)
        mission = root / 'manipulation'
        mission.mkdir()
        (root / 'configuration.json').write_text(json.dumps({'manipulation_dir': 'manipulation'}))
        (mission / 'run.json').write_text(json.dumps({'status': 'running'}))
        process = subprocess.Popen(
            [sys.executable, str(Path(__file__).with_name('record_vehicle_hold.py')), str(root)],
            env=os.environ.copy(), stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            wait_for(lambda: publisher.get_subscription_count() >= 1)
            publisher.publish(String(data='contacts_confirmed'))
            time.sleep(.019)
            publisher.publish(String(data='payload_scene_added'))
            events = root / 'vehicle_phase_events.jsonl'
            wait_for(lambda: events.exists() and len(events.read_text().splitlines()) >= 2)
            rows = [json.loads(line) for line in events.read_text().splitlines()]
            assert [row['phase'] for row in rows] == ['contacts_confirmed', 'payload_scene_added'], rows
            assert all('wall_unix_s' in row and 'receipt_sim_ns' in row for row in rows)
            assert (root / 'vehicle_hold_trace.jsonl').read_text() == ''
            (mission / 'run.json').write_text(json.dumps({'status': 'workflow_completed'}))
            stdout, stderr = process.communicate(timeout=5)
            assert process.returncode == 0, (stdout, stderr)
            print('PASS: both 19 ms-spaced phase events retained with no pose samples')
        finally:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=5)
finally:
    node.destroy_node()
    rclpy.shutdown()
