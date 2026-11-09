"""Replay hold observations against the original and instrumented verifier."""
import ast
import argparse
from collections import Counter
import math
from pathlib import Path
from types import SimpleNamespace


def observe_definition(path):
    module = ast.parse(path.read_text())
    verify = next(node for node in module.body if getattr(node, 'name', '') == 'verify')
    return next(node for node in verify.body if getattr(node, 'name', '') == 'observe')


def replay(path, events):
    clock = SimpleNamespace(wall=0.0, sim=0)
    record = {'telemetry': {}}
    scope = {'Counter': Counter, 'math': math, 'time': SimpleNamespace(monotonic=lambda: clock.wall),
             'command': None, 'truth': None, 'record': record,
             'xyz': lambda position: [position.x, position.y, position.z],
             'angle_difference': lambda a, b: b.angle}

    def spin_once(unused, timeout_sec):
        if not events:
            clock.wall = 81.0
            return
        event = events.pop(0)
        clock.wall, clock.sim = event['wall'], event['sim_ns']
        position = SimpleNamespace(x=event.get('error', 0.0), y=0.0, z=0.0)
        truth = SimpleNamespace(position=position, orientation=SimpleNamespace(angle=event.get('angle', 0.0)))
        command = SimpleNamespace(header=SimpleNamespace(frame_id=event.get('frame', 'world')),
                                  pose=SimpleNamespace(position=SimpleNamespace(x=0., y=0., z=0.),
                                                       orientation=None))
        scope['truth'] = (clock.wall - event.get('truth_age', 0.0), truth)
        scope['command'] = (clock.wall - event.get('command_age', 0.0), command)

    scope['rclpy'] = SimpleNamespace(spin_once=spin_once)
    scope['node'] = SimpleNamespace(get_clock=lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=clock.sim)))
    definition = observe_definition(path)
    exec(compile(ast.Module(body=[definition], type_ignores=[]), str(path), 'exec'), scope)
    try:
        result = scope['observe']([0., 0., 0.], 'worksite')
    except RuntimeError as error:
        result = str(error)
    return result, record


base = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--baseline', type=Path,
                    default=base.parent / 'integrated_trial_37/verify_vehicle_transit.py')
original = parser.parse_args().baseline
current = base / 'verify_vehicle_transit.py'
success = [{'wall': i / 10, 'sim_ns': i * 1_000_000_000} for i in (1, 2, 3)]
interruptions = {
    'stale_truth_polls': {'truth_age': .4},
    'stale_command_polls': {'command_age': .6},
    'position_rejection_samples': {'error': .016},
    'attitude_rejection_samples': {'angle': 6.0},
    'command_mismatch_samples': {'frame': 'ocean'},
    'missing_clock_samples': {'sim_ns': 0},
}
before, unused = replay(original, [dict(event) for event in success])
after, record = replay(current, [dict(event) for event in success])
assert before == after and isinstance(after, dict)
assert record['diagnostics']['worksite']['longest_valid_hold_sim_s'] == 2.0
for reason, bad in interruptions.items():
    events = [dict(event) for event in success]
    events[1].update(bad)
    before, unused = replay(original, [dict(event) for event in events])
    after, record = replay(current, [dict(event) for event in events])
    assert before == after and isinstance(after, str), reason
    assert record['diagnostics']['worksite']['rejection_counts'][reason] > 0, reason
print('PASS: fresh hold and six interruption cases match the original acceptance behavior')
