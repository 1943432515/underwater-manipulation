"""Compare spatial pixel variation in a fixed, visually uniform camera patch."""
import argparse
import json
from pathlib import Path
from statistics import median

import cv2


def measure(root):
    config = json.loads((root / 'configuration.json').read_text())
    trial = root / config['manipulation_dir']
    approach = trial / 'approach'
    with (trial / 'contacts/trace.jsonl').open() as trace:
        started = next(row['wall_unix_s'] for line in trace
                       if (row := json.loads(line))['kind'] == 'phase' and row['value'] == 'approach_started')
    values = []
    with (approach / 'trace.jsonl').open() as trace:
        for line in trace:
            row = json.loads(line)
            if row['kind'] != 'image' or row['received_wall_unix_s'] >= started:
                continue
            frame = cv2.imread(str(approach / row['file']))
            if frame is None:
                raise ValueError(f"Recorded frame missing: {row['file']}")
            height, width = frame.shape[:2]
            patch = frame[height // 10:height // 5, 2 * width // 5:3 * width // 5]
            values.append(patch.std(axis=(0, 1)).tolist())
            if len(values) == 20:
                break
    if len(values) < 10:
        raise ValueError(f'Fewer than 10 recorded pre-approach images in {root}')
    return {
        'run': root.name,
        'configured_noise_stddev_normalized': config.get('camera_noise_stddev', 0.0),
        'sampled_frames': len(values),
        'median_patch_spatial_stddev_bgr_8bit': [median(channel) for channel in zip(*values)],
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    args = parser.parse_args()
    print(json.dumps({
        'runs': [measure(root) for root in args.runs],
        'note': 'Top-center flat background patch in the first 20 retained pre-approach images. '
                'Spatial variation is a check on image perturbation, not a calibration of the shader.',
    }, indent=2))
