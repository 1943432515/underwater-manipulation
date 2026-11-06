"""Test scaled correction travel after reproducing the trial 14 transport."""
from pathlib import Path

base = Path(__file__).resolve().parent
source = (base / 'run_transport_history_replay.py').read_text(encoding='utf-8-sig')


def replace(old, new):
    global source
    if source.count(old) != 1:
        raise RuntimeError(f'Fixture template changed: {old}')
    source = source.replace(old, new)


replace("out = base / 'transport_history_replay_01'", "out = base / 'bounded_step_replay_01'")
replace("    for index, profile in enumerate(('transport_then_timed', 'transport_then_timed'), 1):",
        "    for index, scale in enumerate((1.0, .35, .35, 1.0), 1):\n"
        "        profile = 'full' if scale == 1.0 else 'short'")
replace("'profile': profile, 'center_in_m1'", "'profile': profile, 'correction_scale': scale, 'center_in_m1'")
replace("            move(end_joints, duration, waypoints)", '''            scaled = [(ns, [start + scale * (position - start) for start, position in zip(start_joints, values)])
                      for ns, values in waypoints]
            move(scaled[-1][1], duration, scaled)''')
replace("    last_error = None\n    while", "    last_error = None\n    while")
replace("""            tf = buffer.lookup_transform('world', 'bluerov2/alpha5_m1_link',
                                         rclpy.time.Time.from_msg(truth_stamp)).transform""", """            at = rclpy.time.Time.from_msg(truth_stamp)
            tf = buffer.lookup_transform('world', 'bluerov2/alpha5_m1_link', at).transform
            base_tf = buffer.lookup_transform('bluerov2/base_link', 'world', at).transform""")
replace("        return {'center_in_wrist_m': rotated(inverse, relative_world), 'center_world_m': center,",
        """        in_base = [value + getattr(base_tf.translation, axis) for axis, value in zip('xyz', rotated(base_tf.rotation, center))]
        return {'center_in_wrist_m': rotated(inverse, relative_world), 'center_world_m': center,
                'center_in_base_m': in_base, 'goal_error_m': math.dist(in_base, [.55, .2, -.12]),""")
replace("            row['after_motion'] = relative_sample()", """            row['after_motion'] = relative_sample()
            row['base_error_change_m'] = row['after_motion']['goal_error_m'] - row['before_motion']['goal_error_m']""")
(base / 'run_bounded_step_replay.py').write_text(source.rstrip() + '\n')
