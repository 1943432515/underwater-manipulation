"""Render recorded transit telemetry and retained camera frames."""
import argparse
from bisect import bisect_right
import json
from pathlib import Path

import cv2
import numpy as np


base = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--trial', type=Path, default=base / 'integrated_trial28',
                    help='Trial directory with raw_records.zip already extracted')
parser.add_argument('--output', type=Path, default=base / 'trial28_full_cycle_demo.webm')
parser.add_argument('--title', default='BlueROV2 + Reach Alpha 5 | Trial 28')
args = parser.parse_args()
trial = args.trial
approach = trial / 'manipulation/approach'


def records(path, kind):
    return [row for line in path.read_text().splitlines()
            if (row := json.loads(line))['kind'] == kind]


frames = records(approach / 'trace.jsonl', 'image')
phases = records(trial / 'manipulation/contacts/trace.jsonl', 'phase')
phase_times = [row['wall_unix_s'] for row in phases]
phase_labels = {
    'approach_started': 'Approaching target',
    'visual_lock_acquired': 'Visual lock | final approach and alignment',
    'closing': 'Closing gripper',
    'contacts_confirmed': 'Bilateral contact confirmed',
    'payload_scene_added': 'Transporting with physical contact',
    'transport_complete': 'Transport complete',
    'release_started': 'Releasing',
    'released': 'Released',
}
outcome = json.loads((trial / 'analysis.json').read_text())
assert outcome['integrated_pass'] and phases[-1]['value'] == 'released'
assert frames[0]['received_wall_unix_s'] < phase_times[0] < phase_times[-1] < frames[-1]['received_wall_unix_s']

destination = args.output
width, height, fps = 768, 620, 20
writer = cv2.VideoWriter(str(destination), cv2.VideoWriter_fourcc(*'VP80'), fps, (width, height))
if not writer.isOpened():
    raise RuntimeError('OpenCV could not open the VP8 video writer')


def label(frame, message, x, y, scale=.64, color=(239, 244, 246)):
    cv2.putText(frame, message, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


transit = json.loads((trial / 'transit.json').read_text())
transit_rows = [(leg, row) for leg in ('staging', 'worksite') for row in transit['telemetry'][leg]]
assert outcome['transit_pass'] and transit['status'] == 'completed'
start_ns = transit_rows[0][1]['sim_ns']
span_ns = transit_rows[-1][1]['sim_ns'] - start_ns
plot_left, plot_right, plot_top, plot_bottom = 92, 722, 151, 458
x_values = [row[key][0] for _, row in transit_rows for key in ('truth_world_m', 'command_world_m')]
lower_x = min(x_values) - .015
upper_x = max(x_values) + .015


def plot_point(row, key):
    time_fraction = (row['sim_ns'] - start_ns) / span_ns
    position_fraction = (row[key][0] - lower_x) / (upper_x - lower_x)
    return (round(plot_left + time_fraction * (plot_right - plot_left)),
            round(plot_bottom - position_fraction * (plot_bottom - plot_top)))


def transit_frame(index):
    leg, row = transit_rows[index]
    frame = np.full((height, width, 3), (32, 29, 25), dtype=np.uint8)
    label(frame, args.title, 24, 31, .77)
    label(frame, 'Recorded Gazebo vehicle telemetry | time-lapse', 24, 56, .55)
    label(frame, 'Vehicle position in world X (m)', plot_left, 116, .63)
    cv2.rectangle(frame, (plot_left, plot_top), (plot_right, plot_bottom), (99, 94, 86), 1)
    for y_value in (.90, .95, 1.00):
        y = round(plot_bottom - (y_value - lower_x) / (upper_x - lower_x) * (plot_bottom - plot_top))
        cv2.line(frame, (plot_left, y), (plot_right, y), (69, 66, 62), 1)
        label(frame, f'{y_value:.2f}', 40, y + 5, .49)
    for t in (0, 5, 10, 15):
        x = round(plot_left + t * 1e9 / span_ns * (plot_right - plot_left))
        cv2.line(frame, (x, plot_bottom), (x, plot_bottom + 5), (99, 94, 86), 1)
        label(frame, str(t), x - 4, plot_bottom + 23, .48)
    label(frame, 'Elapsed simulation time (s)', 296, plot_bottom + 47, .53)
    for key, color in (('command_world_m', (171, 165, 155)), ('truth_world_m', (185, 238, 169))):
        points = np.array([plot_point(sample, key) for _, sample in transit_rows[:index + 1]], dtype=np.int32)
        cv2.polylines(frame, [points], False, color, 2, cv2.LINE_AA)
        cv2.circle(frame, tuple(points[-1]), 4, color, -1, cv2.LINE_AA)
    label(frame, 'Gazebo truth', 93, 143, .45, (185, 238, 169))
    label(frame, 'Position command', 244, 143, .45, (171, 165, 155))
    phase = 'Outbound to staging point' if leg == 'staging' else 'Returning to worksite'
    label(frame, phase, 24, 548, .77, (185, 238, 169))
    label(frame, f"Recorded world X: {row['truth_world_m'][0]:.3f} m", 24, 575, .56)
    return frame


try:
    for index in range(len(transit_rows)):
        writer.write(transit_frame(index))
    for frame_number, row in enumerate(frames, 1):
        source = cv2.imread(str(approach / row['file']))
        if source is None:
            raise RuntimeError(f"Camera frame missing: {row['file']}")
        source_height, source_width = source.shape[:2]
        scale = min(width / source_width, 442 / source_height)
        camera = cv2.resize(source, (round(source_width * scale), round(source_height * scale)))
        frame = cv2.copyMakeBorder(camera, 70, height - 70 - camera.shape[0],
                                   (width - camera.shape[1]) // 2, (width - camera.shape[1] + 1) // 2,
                                   cv2.BORDER_CONSTANT, value=(32, 29, 25))
        phase_index = bisect_right(phase_times, row['received_wall_unix_s']) - 1
        phase = 'Ready' if phase_index < 0 else phase_labels[phases[phase_index]['value']]
        label(frame, args.title, 24, 31, .77)
        label(frame, 'Recorded Gazebo camera | time-lapse', 24, 56, .55)
        label(frame, phase, 24, 548, .77, (185, 238, 169))
        label(frame, f"Simulation time {row['source_stamp_ns'] / 1e9:6.2f} s  |  Frame {frame_number}/{len(frames)}",
              24, 575, .56)
        if phase == 'Released':
            error = 1000 * outcome['release']['error_at_two_seconds_m']
            label(frame, f'Release error after 2 s: {error:.2f} mm (limit 6 mm)', 24, 601, .56)
        else:
            label(frame, 'Phase labels follow recorded event receipt times', 24, 601, .49)
        writer.write(frame)
    for _ in range(2 * fps):
        writer.write(frame)
finally:
    writer.release()

capture = cv2.VideoCapture(str(destination))
decoded = 0
try:
    while capture.read()[0]:
        decoded += 1
finally:
    capture.release()
expected = len(transit_rows) + len(frames) + 2 * fps
if decoded != expected:
    raise RuntimeError(f'Expected {expected} decodable frames, found {decoded}')
print(f'{destination.name}: {decoded} verified frames, {decoded / fps:.1f} seconds')
