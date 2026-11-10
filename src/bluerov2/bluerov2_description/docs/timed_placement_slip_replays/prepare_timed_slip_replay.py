"""Build the paired endpoint and source-timed fixture from the verified runner."""
from pathlib import Path

base = Path(__file__).resolve().parent
source = (base / 'run_placement_slip_fixture.py').read_text(encoding='utf-8-sig')


def replace(old, new):
    global source
    if source.count(old) != 1:
        raise RuntimeError(f'Fixture template changed: {old}')
    source = source.replace(old, new)


replace("out = base / 'placement_slip_fixture_04'", "out = base / 'timed_slip_replay_01'")
replace('The same joint-space move tests two initial sphere positions with no attachment.',
        'Endpoint and source-timed correction commands use the same trial 14 offset and duration.')
replace('last_truth_write=0.; last_empty_write=0.', 'last_truth_write=0.; last_empty_write=0.; last_joint_ns=0')
replace('''    global joints
    joints={name:value for name,value in zip(msg.name,msg.position) if 'alpha5_' in name}''',
        '''    global joints, last_joint_ns
    joints={name:value for name,value in zip(msg.name,msg.position) if 'alpha5_' in name}
    ns = stamp(msg)
    if phase.endswith('_motion') and ns - last_joint_ns >= 20_000_000:
        last_joint_ns = ns
        write({'kind': 'joint_feedback', 'source_stamp_ns': ns, 'joints': joints})''')
replace('    return [row[\'arm_and_jaw_positions\'][name] for name in joint_names]', '    return row')
replace('''def move(positions, duration):
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = joint_names
    point = JointTrajectoryPoint(positions=positions)
    point.time_from_start.sec = duration
    goal.trajectory.points = [point]
    write({'kind': 'motion_command', 'positions': positions, 'duration_sim_s': duration})''',
        '''def move(positions, duration, waypoints=None):
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = joint_names
    if waypoints is None:
        waypoints = [(round(duration * 1e9), positions)]
    for ns, values in waypoints:
        point = JointTrajectoryPoint(positions=values)
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(ns, 10**9)
        goal.trajectory.points.append(point)
    write({'kind': 'motion_command', 'waypoints': waypoints, 'duration_sim_s': duration,
           'issued_sim_ns': n.get_clock().now().nanoseconds})''')
replace('''    start_joints = observed_joints_at(trace, motion['start_wall_unix_s'])
    end_joints = observed_joints_at(trace, motion['end_wall_unix_s'])
    result.update(joint_names=joint_names, start_joints_rad=start_joints, end_joints_rad=end_joints, motion_sim_s=4)
    offsets = {trial: json.loads((base / f'physical_trial{trial}/placement_motion.json').read_text())
               ['motions'][1]['start_offset_m'] for trial in (13, 14)}''',
        '''    first = observed_joints_at(trace, motion['start_wall_unix_s'])['joint_stamp_ns']
    last = observed_joints_at(trace, motion['end_wall_unix_s'])['joint_stamp_ns']
    samples = {row['joint_stamp_ns']: [row['arm_and_jaw_positions'][key] for key in joint_names]
               for row in trace if first <= row['joint_stamp_ns'] <= last}
    waypoints = [(ns - first, values) for ns, values in sorted(samples.items())]
    duration = (last - first) / 1e9
    max_gap = max((b[0] - a[0] for a, b in zip(waypoints, waypoints[1:])), default=0) / 1e9
    if not 1 <= duration <= 10 or len(waypoints) < 20 or not 0 < max_gap <= .15:
        raise RuntimeError(f'Invalid source coverage: {duration=}, {max_gap=}, count={len(waypoints)}')
    start_joints, end_joints = waypoints[0][1], waypoints[-1][1]
    result.update(joint_names=joint_names, start_joints_rad=start_joints, end_joints_rad=end_joints,
                  motion_sim_s=duration, first_source_stamp_ns=first, last_source_stamp_ns=last,
                  source_max_gap_sim_s=max_gap, source_waypoints=len(waypoints))
    (out / 'waypoints.json').write_text(json.dumps(waypoints, indent=2) + '\\n')
    offset = motion['start_offset_m']''')
replace('''    for index, trial in enumerate((13, 14, 14, 13), 1):
        offset = offsets[trial]''', "    for index, profile in enumerate(('endpoint', 'timed', 'timed', 'endpoint'), 1):")
replace("'offset_source_trial': trial,", "'offset_source_trial': 14, 'profile': profile,")
replace('        row[\'after_close\'] = relative_sample()', '''        row['after_close'] = relative_sample()
        row['contact_pairs_during_close']=contact_count-before_contacts
        row['joints_after_close']=dict(joints);row['target_after_close']=truth''')
replace('            move(end_joints, 4)', "            move(end_joints, duration, waypoints if profile == 'timed' else None)")
replace('''        row['contact_pairs_during_close']=contact_count-before_contacts
        row['joints_after_close']=dict(joints);row['target_after_close']=truth
        phase=''', '''        phase=''')
(base / 'run_timed_slip_replay.py').write_text('\n'.join(line.rstrip() for line in source.splitlines()) + '\n')
