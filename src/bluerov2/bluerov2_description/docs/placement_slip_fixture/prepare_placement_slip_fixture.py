"""Adapt the existing no-attachment fixture to repeat a recorded correction."""
from pathlib import Path

base = Path(__file__).resolve().parent
source = (base / 'run_jaw_contact_fixture05.py').read_text(encoding='utf-8-sig')


def replace(old, new):
    global source
    if source.count(old) != 1:
        raise RuntimeError(f'Fixture template changed: {old}')
    source = source.replace(old, new)


replace('import rclpy\n', '''import rclpy
from collections import deque
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from geometry_msgs.msg import Quaternion
''')
replace("out=Path('/mnt/c/Users/A/Documents/ChatGPT/大四毕设/output/jaw_contact_fixture_05')", '''base = Path(__file__).resolve().parent
out = base / 'placement_slip_fixture_04' ''')
replace('No attach command, arm motion or visual grasp claim.',
        'The same joint-space move tests two initial sphere positions with no attachment.')
replace('truth=None; truth_count=0', 'truth=None; truth_history=deque(maxlen=150); truth_count=0')
replace('truth_count+=1\n    if time.monotonic()',
        'truth_count+=1\n    truth_history.append((msg.header.stamp, truth))\n    if time.monotonic()')

replace('try:\n    spin(2)', '''joint_names = [f'bluerov2/alpha5_axis_{axis}' for axis in 'bcde']
action = ActionClient(n, FollowJointTrajectory, '/joint_trajectory_controller/follow_joint_trajectory')


def observed_joints_at(trace, stamp):
    row = min(trace, key=lambda sample: abs(sample['received_wall_unix_s'] - stamp))
    if abs(row['received_wall_unix_s'] - stamp) > .15:
        raise RuntimeError('No nearby joint sample at motion endpoint')
    return [row['arm_and_jaw_positions'][name] for name in joint_names]


def move(positions, duration):
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = joint_names
    point = JointTrajectoryPoint(positions=positions)
    point.time_from_start.sec = duration
    goal.trajectory.points = [point]
    write({'kind': 'motion_command', 'positions': positions, 'duration_sim_s': duration})
    handle = future(action.send_goal_async(goal))
    if not handle.accepted:
        raise RuntimeError('Fixture trajectory rejected')
    reply = future(handle.get_result_async(), 25)
    if reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code != 0:
        raise RuntimeError('Fixture trajectory failed')


def relative_sample():
    from tf2_ros import TransformException
    until = time.monotonic() + 6.0
    last_error = None
    while time.monotonic() < until:
        spin(.05)
        if len(truth_history) < 6:
            continue
        try:
            latest = buffer.lookup_transform('world', 'bluerov2/alpha5_m1_link', rclpy.time.Time())
            older = [sample for sample in truth_history if
                     sample[0].sec * 10**9 + sample[0].nanosec <= stamp(latest)]
            if not older:
                last_error = f'no truth at or before latest TF at {stamp(latest)}'
                continue
            truth_stamp, center = older[-1]
            truth_ns = truth_stamp.sec * 10**9 + truth_stamp.nanosec
            if abs(stamp(latest) - truth_ns) > 100_000_000:
                last_error = f'latest TF at {stamp(latest)}, closest truth at {truth_ns}'
                continue
            tf = buffer.lookup_transform('world', 'bluerov2/alpha5_m1_link',
                                         rclpy.time.Time.from_msg(truth_stamp)).transform
        except TransformException as error:
            last_error = str(error)
            continue
        relative_world = [p - getattr(tf.translation, axis) for axis, p in zip('xyz', center)]
        q = tf.rotation
        inverse = Quaternion(x=-q.x, y=-q.y, z=-q.z, w=q.w)
        return {'center_in_wrist_m': rotated(inverse, relative_world), 'center_world_m': center,
                'stamp_sim_ns': truth_stamp.sec * 10**9 + truth_stamp.nanosec}
    raise RuntimeError(f'No synchronized target truth and wrist TF: {last_error}')


try:
    spin(2)
    if not action.wait_for_server(timeout_sec=8):
        raise RuntimeError('Trajectory server missing')
    trial14 = base / 'physical_trial14'
    motion = json.loads((trial14 / 'placement_motion.json').read_text())['motions'][1]
    trace = [row for row in map(json.loads, (trial14 / 'approach/trace.jsonl').open())
             if row['kind'] == 'target' and row.get('arm_and_jaw_positions')]
    start_joints = observed_joints_at(trace, motion['start_wall_unix_s'])
    end_joints = observed_joints_at(trace, motion['end_wall_unix_s'])
    result.update(joint_names=joint_names, start_joints_rad=start_joints, end_joints_rad=end_joints, motion_sim_s=4)
    offsets = {trial: json.loads((base / f'physical_trial{trial}/placement_motion.json').read_text())
               ['motions'][1]['start_offset_m'] for trial in (13, 14)}''')
replace('    for offset in [.185]:\n        phase=f\'{offset}_prepare\';jaw(.35);spin(2)', '''    for index, trial in enumerate((13, 14, 14, 13), 1):
        offset = offsets[trial]
        phase=f'{index}_prepare';jaw(.35);spin(2)''')
replace('delta=rotated(tf.rotation,[0,0,offset])', 'delta=rotated(tf.rotation,offset)')
replace('''        tf=buffer.lookup_transform('world','bluerov2/alpha5_m1_link',rclpy.time.Time()).transform
        delta=rotated(tf.rotation,offset); p=tf.translation
        xyz=[p.x+delta[0],p.y+delta[1],p.z+delta[2]]
        row={'center_in_m1':[0,0,offset],'spawn_world_xyz':xyz};result['fixtures'].append(row)''',
        "        row={'fixture': index, 'offset_source_trial': trial, 'center_in_m1': offset}\n"
        "        result['fixtures'].append(row)")
replace('        spin(1)\n        req=SpawnEntity.Request()', '''        move(start_joints, 4)
        from tf2_ros import TransformException
        for attempt in range(10):
            spin(.5)
            try:
                tf=buffer.lookup_transform('world','bluerov2/alpha5_m1_link',rclpy.time.Time()).transform
                break
            except TransformException:
                if attempt == 9:
                    raise
        delta=rotated(tf.rotation,offset); p=tf.translation
        xyz=[p.x+delta[0],p.y+delta[1],p.z+delta[2]]
        row['spawn_world_xyz'] = xyz
        req=SpawnEntity.Request()''')
for phase in ('open', 'closing', 'reopen'):
    replace(f"f'{{offset}}_{phase}'", f"f'{{index}}_{phase}'")
replace('''        if row['contact_gate_confirmed'] != (offset==.185):
            raise RuntimeError('Contact gate result disagrees with fixture expectation')''', '''        row['after_close'] = relative_sample()
        if row['contact_gate_confirmed']:
            phase = f'{index}_hold_before_motion'
            spin(1.5)
            row['before_motion'] = relative_sample()
            phase = f'{index}_motion'
            move(end_joints, 4)
            spin(1.5)
            row['after_motion'] = relative_sample()
            row['stationary_shift_m'] = math.dist(row['after_close']['center_in_wrist_m'],
                                                  row['before_motion']['center_in_wrist_m'])
            row['motion_shift_m'] = math.dist(row['before_motion']['center_in_wrist_m'],
                                             row['after_motion']['center_in_wrist_m'])''')
(base / 'run_placement_slip_fixture.py').write_text(source)

recovery = (base / 'recover_physical_trial01.py').read_text(encoding='utf-8-sig')
assert recovery.count('physical_trial01/recovery.json') == 1
(base / 'recover_physical_trial14.py').write_text(
    recovery.replace('physical_trial01/recovery.json', 'physical_trial14_recovery.json')
            .replace('failed first physical mission', 'failed trial 14'))
