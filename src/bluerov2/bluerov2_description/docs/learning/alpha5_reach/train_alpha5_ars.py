"""Train a small linear reaching policy by augmented random search (ARS).

Training uses seeds 0..31; evaluation uses disjoint seeds 1000..1039.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from alpha5_reach_env import Alpha5ReachEnv
from evaluate_alpha5_reach import evaluate


def features(observation):
    features = np.asarray(observation[:7], dtype=float).copy()
    features[4:] *= 10.0  # meters to roughly joint-normalized scale
    return np.r_[features, 1.0]


def policy(weights):
    return lambda env: np.tanh(weights @ features(env._observation())).astype(np.float32)


def episode_return(env, seed, weights):
    observation, _ = env.reset(seed=seed)
    total = 0.0
    while True:
        observation, reward, terminated, truncated, _ = env.step(
            np.tanh(weights @ features(observation)).astype(np.float32))
        total += reward
        if terminated or truncated:
            return total


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--iterations', type=int, default=24)
    args = parser.parse_args()
    env = Alpha5ReachEnv(args.urdf)
    rng = np.random.default_rng(20261110)
    weights = np.zeros((4, 8))
    directions = 8
    delta_scale = 0.10
    learning_rate = 0.06
    history = []
    for iteration in range(args.iterations):
        deltas = rng.normal(size=(directions, *weights.shape))
        seeds = rng.choice(np.arange(32), size=4, replace=False)
        scores = np.array([[
            np.mean([episode_return(env, int(seed), weights + sign * delta_scale * delta)
                     for seed in seeds]) for sign in (1, -1)]
            for delta in deltas])
        top = np.argsort(np.max(scores, axis=1))[-4:]
        scale = max(float(np.std(scores[top])), 1e-6)
        gradient = sum((scores[j, 0] - scores[j, 1]) * deltas[j] for j in top)
        weights += learning_rate * gradient / (len(top) * scale)
        if (iteration + 1) % 4 == 0 or iteration == 0:
            row = {'iteration': iteration + 1,
                   'train_return_mean': float(np.mean(scores)),
                   'test': evaluate(env, range(1000, 1040), policy(weights))}
            history.append({key: value for key, value in row.items() if key != 'test'} |
                           {'test_successes': row['test']['successes'],
                            'test_median_distance_m': row['test']['median_final_distance_m']})
            print(history[-1], flush=True)
    result = {'method': 'augmented random search, linear tanh policy',
              'scope': 'fixed-base, collision-free, kinematic local reaching only',
              'train_seeds': list(range(32)), 'test_seeds': list(range(1000, 1040)),
              'iterations': args.iterations, 'directions': directions,
              'perturbation_sigma': delta_scale, 'learning_rate': learning_rate,
              'weights': weights.tolist(), 'history': history,
              'test': evaluate(env, range(1000, 1040), policy(weights))}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n')


if __name__ == '__main__':
    main()
