"""Gymnasium local-reaching task grounded in the integrated BlueROV2 URDF.

This is a kinematic surrogate. It has no vehicle motion, contacts, dynamics,
camera, or grasp/release. Results cannot establish physical pick-and-place.
"""
from pathlib import Path

import gymnasium as gym
from gymnasium import spaces
import numpy as np

from alpha5_fk import Alpha5Chain


# Mean configurations measured in frozen integrated trial 46, in e,d,c,b order.
PREGRASP = np.array([3.063, -0.55835, 0.23558, 0.00784])
GRASP = np.array([3.32421, 0.18057, 1.16377, 0.00295])
GOAL_SPREAD = np.array([0.10, 0.12, 0.12, 0.0])
START_SPREAD = np.array([0.02, 0.02, 0.02, 0.0])


class Alpha5ReachEnv(gym.Env):
    """Move the fixed-base arm contact center to a sampled reachable goal."""

    metadata = {"render_modes": []}

    def __init__(self, urdf: str | Path, max_steps: int = 80):
        super().__init__()
        self.chain = Alpha5Chain(Path(urdf))
        assert [name.rsplit('/', 1)[-1] for name in self.chain.names] == [
            'alpha5_axis_e', 'alpha5_axis_d',
            'alpha5_axis_c', 'alpha5_axis_b']
        self.max_steps = max_steps
        self.step_size = np.array([0.08, 0.08, 0.08, 0.08])
        self.action_space = spaces.Box(-1.0, 1.0, shape=(4,), dtype=np.float32)
        # q scaled to [-1,1], tip-goal displacement in meters, steps remaining.
        self.observation_space = spaces.Box(
            low=np.array([-1.0] * 4 + [-2.0] * 3 + [0.0], dtype=np.float32),
            high=np.array([1.0] * 4 + [2.0] * 3 + [1.0], dtype=np.float32),
            dtype=np.float32)
        self.q = PREGRASP.copy()
        self.goal = self.chain.position(GRASP)
        self.steps = 0

    def _observation(self):
        middle = self.chain.limits.mean(axis=1)
        half = np.diff(self.chain.limits, axis=1).ravel() / 2
        normalized_q = (self.q - middle) / half
        delta = self.goal - self.chain.position(self.q)
        return np.r_[normalized_q, delta, 1 - self.steps / self.max_steps].astype(np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        options = options or {}
        q_goal = GRASP + self.np_random.uniform(-GOAL_SPREAD, GOAL_SPREAD)
        self.goal = self.chain.position(q_goal) if 'goal' not in options else np.asarray(options['goal'], dtype=float)
        self.q = np.clip(
            PREGRASP + self.np_random.uniform(-START_SPREAD, START_SPREAD),
            self.chain.limits[:, 0], self.chain.limits[:, 1])
        self.steps = 0
        return self._observation(), {'goal': self.goal.copy()}

    def step(self, action):
        action = np.asarray(action, dtype=float)
        if action.shape != (4,) or not np.all(np.isfinite(action)):
            raise ValueError('Expected finite four-dimensional action')
        before = np.linalg.norm(self.goal - self.chain.position(self.q))
        self.q = np.clip(self.q + np.clip(action, -1, 1) * self.step_size,
                         self.chain.limits[:, 0], self.chain.limits[:, 1])
        self.steps += 1
        distance = float(np.linalg.norm(self.goal - self.chain.position(self.q)))
        success = distance <= 0.003
        reward = float(100 * (before - distance) - 0.01 + (5 if success else 0))
        return self._observation(), reward, success, self.steps >= self.max_steps, {
            'success': success, 'distance_m': distance}


def dls_action(env: Alpha5ReachEnv, damping: float = 0.01):
    """Damped least-squares position-only inverse kinematics baseline."""
    tip = env.chain.position(env.q)
    residual = env.goal - tip
    epsilon = 1e-5
    jacobian = np.column_stack([
        (env.chain.position(env.q + np.eye(4)[j] * epsilon) - tip) / epsilon
        for j in range(4)])
    direction = jacobian.T @ np.linalg.solve(
        jacobian @ jacobian.T + damping**2 * np.eye(3), residual)
    return np.clip(direction / env.step_size, -1, 1).astype(np.float32)
