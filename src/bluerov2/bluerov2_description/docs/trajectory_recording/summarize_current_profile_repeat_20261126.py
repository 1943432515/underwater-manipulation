import json
from pathlib import Path
import re
from statistics import mean, median

home = Path.home()
roots = {
    (1, 'constant'): home / 'current_profile_repeat_20261126/pair_01_constant',
    (1, 'sine'): home / 'current_profile_repeat_20261126/pair_01_sine',
    (2, 'constant'): home / 'current_profile_repeat_20261126_retry2/pair_02_constant',
    (2, 'sine'): home / 'current_profile_repeat_20261126_retry/pair_02_sine',
}
for pair in range(3, 11):
    for profile in ('constant', 'sine'):
        roots[pair, profile] = home / f'current_profile_repeat_20261126_retry3/pair_{pair:02d}_{profile}'

rows = []
pattern = re.compile(r'Predicted alignment from pregrasp visual lock: error=([0-9.]+) m')
for pair in range(1, 11):
    for profile in ('constant', 'sine'):
        root = roots[pair, profile]
        analysis = json.loads((root / 'analysis.json').read_text())
        config = json.loads((root / 'configuration.json').read_text())
        mission = (root / 'manipulation/mission.txt').read_text()
        alignments = [float(value) for value in pattern.findall(mission)]
        assert config['revision'] == '100c5b9f053faebf9a522c59b4e935ef418ffa3d'
        assert config['target_world_xyz'] == [1.54, .12, -1.15]
        assert config['camera_noise_stddev'] == .12
        assert config['camera_tilt_rad'] == .147
        assert config['water_current_world_mps'] == [0, .1, 0]
        assert config['water_current_profile'] == profile
        assert config['water_current_amplitude_world_mps'] == ([0, .05, 0] if profile == 'sine' else [0, 0, 0])
        assert config['water_current_frequency_hz'] == .1
        assert config['grasp_correction_gain'] == .75
        assert config['jaw_open_angle_rad'] == .42
        assert config['visual_worksite'] is True
        assert analysis['current_delivery_pass'] is True
        row = {
            'pair': pair, 'profile': profile, 'path': str(root),
            'integrated_pass': analysis['integrated_pass'],
            'workflow_completed': analysis['manipulation_status'] == 'workflow_completed',
            'current_delivery_pass': analysis['current_delivery_pass'],
            'release_accuracy_pass': analysis['release_accuracy_pass'],
            'release_coverage_ok': analysis['release'].get('coverage_ok'),
            'marker_error_m': analysis['fixed_world_marker_error_m'],
            'release_max_error_m': analysis['release'].get('max_error_m'),
            'vehicle_max_position_error_m': analysis['hold']['max_position_error_m'],
            'grasp_first_alignment_m': alignments[0] if alignments else None,
            'grasp_final_alignment_m': alignments[-1] if alignments else None,
            'grasp_corrections': max(len(alignments) - 1, 0),
            'water_y_range_mps': analysis['current_delivery']['observed_component_ranges_mps'][1],
        }
        rows.append(row)

assert len(rows) == 20
for profile in ('constant', 'sine'):
    group = [row for row in rows if row['profile'] == profile]
    print(profile, 'n=', len(group), 'workflow=', sum(row['workflow_completed'] for row in group),
          'strict_pass=', sum(row['integrated_pass'] for row in group),
          'marker_mean_mm=', round(mean(row['marker_error_m'] for row in group) * 1000, 3),
          'marker_median_mm=', round(median(row['marker_error_m'] for row in group) * 1000, 3),
          'marker_range_mm=', [round(min(row['marker_error_m'] for row in group) * 1000, 3),
                              round(max(row['marker_error_m'] for row in group) * 1000, 3)],
          'vehicle_max_mean_mm=', round(mean(row['vehicle_max_position_error_m'] for row in group) * 1000, 3),
          'grasp_final_mean_mm=', round(mean(row['grasp_final_alignment_m'] for row in group) * 1000, 3),
          'grasp_final_max_mm=', round(max(row['grasp_final_alignment_m'] for row in group) * 1000, 3),
          'corrections_mean=', round(mean(row['grasp_corrections'] for row in group), 2))

paired_marker_diffs = [next(row['marker_error_m'] for row in rows if row['pair'] == pair and row['profile'] == 'sine')
                       - next(row['marker_error_m'] for row in rows if row['pair'] == pair and row['profile'] == 'constant')
                       for pair in range(1, 11)]
print('paired_marker_sine_minus_constant_mean_mm', round(mean(paired_marker_diffs) * 1000, 3),
      'positive_pairs', sum(diff > 0 for diff in paired_marker_diffs))
for row in rows:
    print(f"{row['pair']:02d} {row['profile']:8} workflow={row['workflow_completed']} "
          f"strict={row['integrated_pass']} marker_mm={row['marker_error_m']*1000:.3f} "
          f"vehicle_max_mm={row['vehicle_max_position_error_m']*1000:.3f} "
          f"grasp_final_mm={row['grasp_final_alignment_m']*1000:.1f} "
          f"corrections={row['grasp_corrections']} current_y_range={row['water_y_range_mps']:.4f}")

output = home / 'current_profile_repeat_20261126_summary.json'
output.write_text(json.dumps({'rows': rows, 'paired_marker_diffs_m': paired_marker_diffs}, indent=2) + '\n')
print('SUMMARY', output)
