"""
tdcr_env.py  —  Gymnasium environment for TDCR RL training (fixed)

Key fixes vs original:
  1. observation = actual tip XYZ (not target — that was the bug)
  2. observation_space sized to real robot workspace
  3. Richer shaped reward: progress + distance + goal bonus + smoothness
  4. Proper reset with settle wait
  5. step() waits for SOFA state file to update before reading
"""

import gymnasium as gym
from gymnasium import spaces
import numpy as np
import json, os, time

HERE       = os.path.dirname(os.path.abspath(__file__))
CMD_FILE   = os.path.join(HERE, 'tdcr_cmd.json')
STATE_FILE = os.path.join(HERE, 'tdcr_state.json')

# ── Workspace bounds (mm) — for a 111mm robot bending up to ~60mm ──
TIP_MIN = np.array([-65.0,  40.0, -65.0], dtype=np.float32)
TIP_MAX = np.array([ 65.0, 115.0,  65.0], dtype=np.float32)

NUM_CABLES = 9
MAX_PULL = 25.0   # mm, max per cable (matches tdcr.py)

SOFA_STEP_WAIT = 0.08   # s — time for SOFA to process one action
RESET_WAIT     = 0.4    # s — time for robot to settle after reset
SETTLE_STEPS   = 5      # how many state-file updates to wait per action


class TDCREnv(gym.Env):
    """
    Observation  : tip XYZ in mm, shape (3,) float32
    Action       : cable pulls [c1..c9] in mm, each in [0, MAX_PULL]
    Reward       : shaped — progress toward target + goal bonus + smoothness
    Done         : dist < 5 mm  OR  step >= max_steps
    """

    metadata = {'render_modes': []}

    def __init__(self, target: list = None, max_steps: int = 200):
        super().__init__()

        self.action_space = spaces.Box(
            low=0.0, high=float(MAX_PULL), shape=(NUM_CABLES,), dtype=np.float32)

        self.observation_space = spaces.Box(
            low=TIP_MIN, high=TIP_MAX, dtype=np.float32)

        self._fixed_target  = np.array(target, dtype=np.float32) if target else None
        self.target         = np.zeros(3, dtype=np.float32)
        self._max_steps     = max_steps
        self._step_count    = 0
        self._prev_dist     = None
        self._prev_action   = np.zeros(NUM_CABLES, dtype=np.float32)

        self._write_cmd([0.0] * NUM_CABLES, reset=False)

    # ── Internal helpers ────────────────────────────────────

    def _sample_target(self) -> np.ndarray:
        if self._fixed_target is not None:
            return self._fixed_target.copy()
        # Sample inside workspace sphere so target is reachable
        return self.np_random.uniform(TIP_MIN, TIP_MAX).astype(np.float32)

    def _write_cmd(self, cables, reset: bool = False):
        c = list(cables) if hasattr(cables, '__iter__') else []
        while len(c) < NUM_CABLES:
            c.append(0.0)
        c = [float(x) for x in c[:NUM_CABLES]]
        cmd = {
            'c':     c,
            'young': 600.0,
            'reset': bool(reset),
        }
        try:
            with open(CMD_FILE, 'w') as f:
                json.dump(cmd, f)
        except Exception as e:
            print(f'[ENV] CMD write error: {e}')

    def _read_tip(self) -> np.ndarray | None:
        """Return tip XYZ from SOFA state file, or None if unavailable."""
        if not os.path.exists(STATE_FILE):
            return None
        try:
            with open(STATE_FILE) as f:
                state = json.load(f)
            tip = state.get('tip')
            if tip and len(tip) == 3:
                return np.array(tip, dtype=np.float32)
        except Exception:
            pass
        return None

    def _wait_for_update(self, timeout: float = 2.0):
        """Block until SOFA writes a new state, or timeout."""
        if not os.path.exists(STATE_FILE):
            time.sleep(SOFA_STEP_WAIT)
            return
        try:
            mtime_before = os.path.getmtime(STATE_FILE)
        except Exception:
            time.sleep(SOFA_STEP_WAIT)
            return
        t0 = time.time()
        while time.time() - t0 < timeout:
            time.sleep(0.02)
            try:
                if os.path.getmtime(STATE_FILE) > mtime_before:
                    return
            except Exception:
                pass

    # ── Gym API ─────────────────────────────────────────────

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)

        # Reset robot to neutral
        self._write_cmd([0.0] * NUM_CABLES, reset=True)
        time.sleep(RESET_WAIT)

        self.target       = self._sample_target()
        self._step_count  = 0
        self._prev_action = np.zeros(NUM_CABLES, dtype=np.float32)

        tip = self._read_tip()
        if tip is None:
            print('[ENV] WARNING: Cannot read SOFA state. Is SOFA running + Play pressed?')
            tip = np.zeros(3, dtype=np.float32)

        self._prev_dist = float(np.linalg.norm(tip - self.target))
        obs  = np.clip(tip, TIP_MIN, TIP_MAX)
        info = {'target': self.target.tolist(), 'tip': tip.tolist()}
        return obs, info

    def step(self, action: np.ndarray):
        action = np.asarray(action, dtype=np.float32).reshape(-1)
        if action.size < NUM_CABLES:
            action = np.pad(action, (0, NUM_CABLES - action.size))
        action = action[:NUM_CABLES]
        action = np.clip(action, 0.0, MAX_PULL).astype(np.float32)

        # Send cable commands to SOFA
        self._write_cmd(action)

        # Wait for SOFA to move the robot
        for _ in range(SETTLE_STEPS):
            self._wait_for_update()

        # Read new tip position
        tip = self._read_tip()
        if tip is None:
            obs = np.zeros(3, dtype=np.float32)
            return obs, -100.0, False, True, {'error': 'sofa_not_running'}

        # ── Shaped reward ───────────────────────────────────
        dist = float(np.linalg.norm(tip - self.target))

        # (a) Progress: reward for getting closer this step
        progress   = (self._prev_dist - dist) if self._prev_dist is not None else 0.0
        r_progress = progress * 2.0

        # (b) Continuous distance penalty
        r_dist = -dist * 0.05

        # (c) Big bonus for reaching the target
        r_goal = 100.0 if dist < 5.0 else 0.0

        # (d) Smoothness: penalise large cable changes
        delta   = float(np.linalg.norm(action - self._prev_action))
        r_smooth = -delta * 0.02

        reward = r_progress + r_dist + r_goal + r_smooth

        # ── Episode end conditions ──────────────────────────
        self._step_count += 1
        terminated = dist < 5.0                           # reached goal
        truncated  = self._step_count >= self._max_steps  # time limit

        self._prev_dist   = dist
        self._prev_action = action.copy()

        obs  = np.clip(tip, TIP_MIN, TIP_MAX)
        info = {
            'dist_mm': round(dist, 2),
            'target':  self.target.tolist(),
            'tip':     tip.tolist(),
            'step':    self._step_count,
        }
        return obs, float(reward), terminated, truncated, info

    def close(self):
        self._write_cmd([0.0] * NUM_CABLES, reset=True)
