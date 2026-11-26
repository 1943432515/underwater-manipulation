import json
import math
from pathlib import Path
import re
from statistics import mean

root = Path('/home/qx012/random_positions_current_20261126')
plan = json.loads((root / 'plan.json').read_text())
rows = []
for index, position in enumerate(plan['positions_world_m'], start=1):
    for profile in ('constant', 'sine'):
        trial = root / f'position_{index:02d}_{profile}'
        config = json.loads((trial / 'configuration.json').read_text())
        analysis = json.loads((trial / 'analysis.json').read_text())
        worksite = json.loads((trial / 'visual_worksite.json').read_text())
        scene = json.loads((trial / 'manipulation/scene_audit.json').read_text())
        mission = (trial / 'manipulation/mission.txt').read_text()
        grasp = [float(value) for value in re.findall(
            r'Predicted alignment from pregrasp visual lock: error=([0-9.]+) m', mission)]
        assert config['revision'] == plan['revision']
        assert config['target_world_xyz'] == position
        assert config['camera_noise_stddev'] == .12
        assert config['camera_tilt_rad'] == .147
        assert config['water_current_world_mps'] == [0, .1, 0]
        assert config['water_current_profile'] == profile
        assert config['grasp_correction_gain'] == .75
        assert config['jaw_open_angle_rad'] == .42
        assert analysis['current_delivery_pass'] is True
        marker = worksite['fixed_place_world_m']
        actual = scene['mean_xyz_m']
        marker_delta_mm = [round((a - b) * 1000, 3) for a, b in zip(actual, marker)]
        camera = analysis['camera']['by_phase']
        row = {'position_index': index, 'target_world_xyz': position,
               'profile': profile, 'trial_dir': str(trial),
               'integrated_pass': analysis['integrated_pass'],
               'workflow_completed': analysis['manipulation_status'] == 'workflow_completed',
               'marker_error_m': analysis['fixed_world_marker_error_m'],
               'marker_delta_xyz_mm': marker_delta_mm,
               'release_accuracy_pass': analysis['release_accuracy_pass'],
               'release_max_error_m': analysis['release'].get('max_error_m'),
               'worksite_settle_error_m': worksite.get('final_error_m'),
               'vehicle_max_position_error_m': analysis['hold']['max_position_error_m'],
               'camera_approach_median_error_m': camera.get('approach_started', {}).get('median_error_m'),
               'camera_approach_max_error_m': camera.get('approach_started', {}).get('max_error_m'),
               'grasp_final_alignment_m': grasp[-1] if grasp else None,
               'grasp_corrections': max(len(grasp) - 1, 0)}
        rows.append(row)

assert len(rows) == 16
for profile in ('constant', 'sine'):
    group = [row for row in rows if row['profile'] == profile]
    print(profile, 'n', len(group), 'workflow', sum(row['workflow_completed'] for row in group),
          'strict', sum(row['integrated_pass'] for row in group),
          'marker_mean_mm', round(mean(row['marker_error_m'] for row in group)*1000, 3),
          'marker_max_mm', round(max(row['marker_error_m'] for row in group)*1000, 3),
          'vehicle_max_mean_mm', round(mean(row['vehicle_max_position_error_m'] for row in group)*1000, 3))
for index in range(1, 9):
    a = next(row for row in rows if row['position_index']==index and row['profile']=='constant')
    b = next(row for row in rows if row['position_index']==index and row['profile']=='sine')
    print(index, tuple(a['target_world_xyz']), 'constant_marker_mm', round(a['marker_error_m']*1000,3),
          'sine_marker_mm', round(b['marker_error_m']*1000,3),
          'constant_pass', a['integrated_pass'], 'sine_pass', b['integrated_pass'],
          'camera_approach_max_mm', round(a['camera_approach_max_error_m']*1000,2),
          round(b['camera_approach_max_error_m']*1000,2))
for row in rows[-2:]:
    trial = Path(row['trial_dir'])
    trace = [json.loads(line) for line in (trial/'vehicle_hold_trace.jsonl').read_text().splitlines()]
    release = [sample for sample in trace if sample.get('phase_at_receipt') == 'released']
    if release:
        sample = release[-1]
        delta = [round((a-b)*1000,3) for a,b in zip(sample['vehicle_world_m'], sample['goal_world_m'])]
    else:
        delta = None
    print('LAST',row['profile'],'marker_delta_xyz_mm',row['marker_delta_xyz_mm'],
          'vehicle_release_minus_goal_xyz_mm',delta,
          'worksite_settle_error_mm',round(row['worksite_settle_error_m']*1000,3),
          'camera_approach_max_mm',round(row['camera_approach_max_error_m']*1000,3))

(root / 'summary.json').write_text(json.dumps({'plan':plan,'rows':rows},indent=2)+'\n')
