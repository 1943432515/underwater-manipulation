"""Plot raw camera frames and same-area background histograms from three trials."""
import argparse
import json
from pathlib import Path

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

from measure_camera_background_noise import measure


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('runs', nargs=3, type=Path)
parser.add_argument('--output', required=True, type=Path)
args = parser.parse_args()
fig, axes = plt.subplots(2, 3, figsize=(11.2, 6.3), layout='constrained',
                         gridspec_kw={'height_ratios': [1.35, 1]})
for column, root in enumerate(args.runs):
    measured = measure(root)
    config = json.loads((root / 'configuration.json').read_text())
    approach = root / config['manipulation_dir'] / 'approach'
    with (approach / 'trace.jsonl').open() as stream:
        row = next(row for line in stream if (row := json.loads(line))['kind'] == 'image')
    rgb = cv2.cvtColor(cv2.imread(str(approach / row['file'])), cv2.COLOR_BGR2RGB)
    height, width = rgb.shape[:2]
    x0, x1 = 2 * width // 5, 3 * width // 5
    y0, y1 = height // 10, height // 5
    camera = axes[0, column]
    camera.imshow(rgb, interpolation='nearest')
    camera.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False,
                               edgecolor='#1459ad', linewidth=1.8))
    camera.set_title(f"{root.name.replace('integrated_trial', 'Trial ')}  |  Noise setting "
                     f"{measured['configured_noise_stddev_normalized']:.2f}")
    camera.set_axis_off()
    histogram = axes[1, column]
    patch = rgb[y0:y1, x0:x1, 1]
    histogram.hist(patch.ravel(), bins=np.arange(-.5, 256.5, 1),
                   weights=np.full(patch.size, 1 / patch.size), color='#1459ad')
    histogram.set(xlim=(0, 255), ylim=(0, 1.04), xlabel='Green channel level (8 bit)',
                  title=f"Median patch SD over {measured['sampled_frames']} frames: "
                        f"{measured['median_patch_spatial_stddev_bgr_8bit'][1]:.2f}")
    if column == 0:
        histogram.set_ylabel('Share of pixels in shown patch')
    histogram.grid(axis='y', alpha=.25)
fig.suptitle('Gazebo camera noise comparison at target y = 0.05 m', fontsize=15, fontweight='bold')
fig.savefig(args.output, dpi=170)
