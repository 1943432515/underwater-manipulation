"""Fixed-seed local reaching evaluation; no Gazebo process is launched."""
import argparse
import json
from pathlib import Path

import numpy as np

from alpha5_reach_env import Alpha5ReachEnv, dls_action


def run_episode(env, seed, policy):
    env.reset(seed=seed)
    for step in range(env.max_steps):
        action = policy(env)
        _, _, terminated, truncated, info = env.step(action)
        if terminated or truncated:
            return {'seed': seed, 'success': info['success'],
                    'steps': step + 1, 'final_distance_m': info['distance_m']}
    raise AssertionError('Episode did not terminate or truncate')


def evaluate(env, seeds, policy):
    episodes = [run_episode(env, seed, policy) for seed in seeds]
    return {'successes': sum(row['success'] for row in episodes),
            'episodes': len(episodes),
            'median_final_distance_m': float(np.median([row['final_distance_m'] for row in episodes])),
            'median_steps': float(np.median([row['steps'] for row in episodes])),
            'details': episodes}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    env = Alpha5ReachEnv(args.urdf)
    seeds = list(range(1000, 1040))
    result = {
        'scope': 'fixed-base, collision-free, kinematic local reaching only',
        'goal_tolerance_m': 0.003,
        'max_steps': env.max_steps,
        'seeds': seeds,
        'controller': 'damped least-squares position IK',
        'dls': evaluate(env, seeds, dls_action),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print('DLS:', result['dls']['successes'], '/', result['dls']['episodes'],
          'median final distance (m):', result['dls']['median_final_distance_m'])


if __name__ == '__main__':
    main()
