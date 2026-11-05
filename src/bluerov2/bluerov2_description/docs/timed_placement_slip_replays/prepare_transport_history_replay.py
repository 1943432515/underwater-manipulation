"""Add the original transport segment before the timed correction fixture."""
from pathlib import Path

base = Path(__file__).resolve().parent
source = (base / 'run_timed_slip_replay.py').read_text(encoding='utf-8-sig')


def replace(old, new):
    global source
    if source.count(old) != 1:
        raise RuntimeError(f'Fixture template changed: {old}')
    source = source.replace(old, new)


replace("out = base / 'timed_slip_replay_01'", "out = base / 'transport_history_replay_01'")
replace('Endpoint and source-timed correction commands use the same trial 14 offset and duration.',
        'Reclose at the measured pre-transport offset, then replay transport and correction without opening.')
replace("    motion = json.loads((trial14 / 'placement_motion.json').read_text())['motions'][1]",
        "    transport, motion = json.loads((trial14 / 'placement_motion.json').read_text())['motions'][:2]")
replace("    offset = motion['start_offset_m']", '''    transport_first = observed_joints_at(trace, transport['start_wall_unix_s'])['joint_stamp_ns']
    transport_last = observed_joints_at(trace, transport['end_wall_unix_s'])['joint_stamp_ns']
    transport_samples = {row['joint_stamp_ns']: [row['arm_and_jaw_positions'][key] for key in joint_names]
                         for row in trace if transport_first <= row['joint_stamp_ns'] <= transport_last}
    transport_waypoints = [(ns - transport_first, values) for ns, values in sorted(transport_samples.items())]
    transport_duration = (transport_last - transport_first) / 1e9
    transport_gap = max((b[0] - a[0] for a, b in zip(transport_waypoints, transport_waypoints[1:])),
                        default=0) / 1e9
    if not 5 <= transport_duration <= 20 or len(transport_waypoints) < 100 or not 0 < transport_gap <= .15:
        raise RuntimeError(f'Invalid transport source coverage: {transport_duration=}, {transport_gap=}')
    if math.dist(transport_waypoints[-1][1], start_joints) > .01:
        raise RuntimeError('Transport and correction have a discontinuous join')
    result.update(transport_source_waypoints=len(transport_waypoints), transport_duration_sim_s=transport_duration,
                  transport_source_max_gap_sim_s=transport_gap,
                  original_correction_start_offset_m=motion['start_offset_m'])
    (out / 'transport_waypoints.json').write_text(json.dumps(transport_waypoints, indent=2) + '\\n')
    offset = transport['start_offset_m']''')
replace("    for index, profile in enumerate(('endpoint', 'timed', 'timed', 'endpoint'), 1):",
        "    for index, profile in enumerate(('transport_then_timed', 'transport_then_timed'), 1):")
replace('        move(start_joints, 4)', '        move(transport_waypoints[0][1], 8)')
replace("            row['before_motion'] = relative_sample()", '''            row['before_transport'] = relative_sample()
            phase = f'{index}_transport'
            move(transport_waypoints[-1][1], transport_duration, transport_waypoints)
            row['before_motion'] = relative_sample()
            row['transport_shift_m'] = math.dist(row['before_transport']['center_in_wrist_m'],
                                                 row['before_motion']['center_in_wrist_m'])
            row['difference_from_original_correction_start_m'] = math.dist(
                row['before_motion']['center_in_wrist_m'], motion['start_offset_m'])''')
replace("            move(end_joints, duration, waypoints if profile == 'timed' else None)",
        '            move(end_joints, duration, waypoints)')
replace("row['before_motion']['center_in_wrist_m'])\n            row['motion_shift_m']",
        "row['before_transport']['center_in_wrist_m'])\n            row['motion_shift_m']")
(base / 'run_transport_history_replay.py').write_text(source)
