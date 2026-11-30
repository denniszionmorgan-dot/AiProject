"""
CS 3793 drone navigation, method 4/5: SAC (Soft Actor-Critic).

Same sensing, environment and reward as the PPO file, but trained with maximum-entropy RL: the objective
is expected return + alpha * policy entropy, with alpha tuned automatically toward a target entropy. The
entropy bonus keeps the policy exploring (stochastic) instead of collapsing onto the first route that
works, which helps against local minima such as dead-end pockets in obstacle fields. Training randomizes
obstacle layouts AND wind strength every episode (OU-process gusts), so the policy learns to cope with
varying conditions.

Usage:
  python drone_sac.py train --steps 600000 --envs 2 --wind 0.02 [--ent-coef auto|auto_0.1|0.05]
  python drone_sac.py eval --density dense --episodes 10 --wind 0.02 [--stochastic] [--gui]
"""
import argparse, csv, math, time
from collections import deque
import numpy as np
import pybullet as p
from gym_pybullet_drones.envs.CtrlAviary import CtrlAviary
from gym_pybullet_drones.control.DSLPIDControl import DSLPIDControl
from gym_pybullet_drones.utils.enums import DroneModel, Physics

ARENA, CELL, Z = 5.0, 0.25, 0.5           # arena is [-5,5]^2 m, fixed flight altitude (2D problem)
N = int(2 * ARENA / CELL)                  # grid size
RAY_N, RAY_R = 24, 3.0                     # simulated range sensor: 24 rays, 3 m range
START, GOAL = np.array([-4.0, -4.0]), np.array([4.0, 4.0])
DENSITY = {"sparse": 6, "medium": 14, "dense": 24, "extreme": 36, "maze": 0}   # number of obstacles
CTRL_HZ = 48
MAX_REACH = 0.8       # m: cap on how far ahead of the drone a target may be (prevents PID flips)
MAX_STUCK = 0            # any stuck event ends the episode and is scored as a failure


def w2g(x, y):
    return int((x + ARENA) / CELL), int((y + ARENA) / CELL)

def g2w(i, j):
    return np.array([-ARENA + (i + .5) * CELL, -ARENA + (j + .5) * CELL])


# ---------------------------------------------------------------- simulator wrapper
class Sim:
    """PyBullet world + PID low-level controller + simulated range sensor + optional wind.
    wind = scale of the gust force in newtons (the Crazyflie weighs ~0.27 N, so 0.02 is a noticeable breeze).
    Wind is a slowly varying random force (Ornstein-Uhlenbeck), seeded per episode."""
    def __init__(self, gui=False, wind=0.0):
        self.gui, self.wind = gui, wind
        self.env = CtrlAviary(drone_model=DroneModel.CF2X, num_drones=1,
                              initial_xyzs=np.array([[START[0], START[1], Z]]),
                              physics=Physics.PYB, pyb_freq=240, ctrl_freq=CTRL_HZ, gui=gui)
        self.ctrl = DSLPIDControl(drone_model=DroneModel.CF2X)
        self.cid = self.env.CLIENT
        self.obst, self.grid = [], np.zeros((N, N), np.int8)
        self.wind_on, self.wind_v, self.wrng = False, np.zeros(2), np.random.default_rng(0)

    def _box(self, cx, cy, hx, hy):
        col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[hx, hy, 1.0], physicsClientId=self.cid)
        vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[hx, hy, 1.0],
                                  rgbaColor=[.5, .5, .55, 1], physicsClientId=self.cid)
        self.obst.append(p.createMultiBody(0, col, vis, [cx, cy, 1.0], physicsClientId=self.cid))

    def reset(self, density, seed):
        rng = np.random.default_rng(seed)
        self.wrng = np.random.default_rng(seed + 7919)
        self.wind_on, self.wind_v = False, np.zeros(2)
        obs, _ = self.env.reset()
        self.ctrl.reset()
        self.obst = []
        if density == "maze":      # 3 walls, each with a 1.6 m gap at a random spot
            for wx in (-2.0, 0.5, 3.0):
                gy = rng.uniform(-3.5, 3.5)
                self._box(wx, (-5 + gy - .8) / 2, .15, (gy - .8 + 5) / 2)
                self._box(wx, (gy + .8 + 5) / 2, .15, (5 - gy - .8) / 2)
        while len(self.obst) < DENSITY[density]:
            c = rng.uniform(-ARENA + .5, ARENA - .5, 2)
            half = rng.uniform(.2, .5, 2)
            if np.linalg.norm(c - START) < 1.5 or np.linalg.norm(c - GOAL) < 1.5:
                continue
            self._box(c[0], c[1], half[0], half[1])
        self.grid = np.zeros((N, N), np.int8)           # 0 unknown, 1 free, 2 occupied
        for _ in range(CTRL_HZ * 2):                    # take off and settle (no wind yet)
            obs = self.fly_to(obs, START)
        self.wind_on = self.wind > 0
        return obs

    def fly_to(self, obs, xy):
        d = np.asarray(xy, float) - obs[0][:2]               # cap how far ahead of the drone the target may be:
        n = float(np.linalg.norm(d))                         # the PID has no limit on position error, so a target
        if n > MAX_REACH:                                    # >~1 m away commands a tilt steep enough to flip it
            xy = obs[0][:2] + d * (MAX_REACH / n)
        xy = np.clip(xy, -ARENA + .3, ARENA - .3)            # geofence: a real test arena has a boundary
        rpm, _, _ = self.ctrl.computeControlFromState(
            control_timestep=self.env.CTRL_TIMESTEP, state=obs[0],
            target_pos=np.array([xy[0], xy[1], Z]))
        if self.wind_on:
            self.wind_v = 0.98 * self.wind_v + self.wrng.normal(0, 0.15 * self.wind, 2)
            did = self.env.DRONE_IDS[0]
            pos, _ = p.getBasePositionAndOrientation(did, physicsClientId=self.cid)
            k = getattr(self.env, "PYB_STEPS_PER_CTRL", 5)   # bullet clears forces after every physics step
            p.applyExternalForce(did, -1, [self.wind_v[0] * k, self.wind_v[1] * k, 0.0], pos,
                                 p.WORLD_FRAME, physicsClientId=self.cid)
        obs, _, _, _, _ = self.env.step(rpm.reshape(1, 4))
        if self.gui:
            time.sleep(self.env.CTRL_TIMESTEP)   # run at real time so you can watch
        return obs

    def _mark(self, x, y, v):
        i, j = w2g(x, y)
        if 0 <= i < N and 0 <= j < N and self.grid[i, j] != 2:
            self.grid[i, j] = v

    def sense(self, obs, update_grid=True):
        """Ray-cast 'lidar'. Returns the 24 ranges; optionally paints them into the occupancy grid."""
        x, y = obs[0][:2]
        ang = np.linspace(0, 2 * np.pi, RAY_N, endpoint=False)
        d = np.stack([np.cos(ang), np.sin(ang)], 1)
        frm = [[x + .1 * u[0], y + .1 * u[1], Z] for u in d]   # start just outside the drone body
        to = [[x + RAY_R * u[0], y + RAY_R * u[1], Z] for u in d]
        ranges = []
        for u, r in zip(d, p.rayTestBatch(frm, to, physicsClientId=self.cid)):
            hit = r[0] in self.obst
            dist = .1 + (RAY_R - .1) * r[2] if hit else RAY_R
            if update_grid:
                for s in np.arange(0, dist, CELL / 2):
                    self._mark(x + s * u[0], y + s * u[1], 1)
                if hit:
                    self._mark(x + (dist + CELL / 2) * u[0], y + (dist + CELL / 2) * u[1], 2)
            ranges.append(dist)
        return np.array(ranges)

    def crashed(self):
        return any(c[2] in self.obst for c in
                   p.getContactPoints(bodyA=self.env.DRONE_IDS[0], physicsClientId=self.cid))


# ---------------------------------------------------------------- stuck detection / recovery helpers
def blocked(grid, i, j):
    """Occupied if out of bounds or any occupied cell within 1 cell (inflation = drone radius + margin)."""
    if not (0 <= i < N and 0 <= j < N):
        return True
    return (grid[max(i - 1, 0):i + 2, max(j - 1, 0):j + 2] == 2).any()

class StuckMonitor:
    """Stuck = every position in the last `window_s` seconds lies within `min_move` m of the current one."""
    def __init__(self, window_s=3.0, min_move=0.3):
        self.n, self.min_move = int(window_s * CTRL_HZ), min_move
        self.hist = deque(maxlen=self.n)

    def reset(self):
        self.hist.clear()

    def update(self, xy):
        self.hist.append(np.array(xy, float))
        if len(self.hist) < self.n:
            return False
        return float(np.max(np.linalg.norm(np.asarray(self.hist) - self.hist[-1], axis=1))) < self.min_move

def open_dir(ranges, rng):
    """Random direction the range sensor says is open (>= 1.5 m); falls back to the most open ray."""
    ang = np.linspace(0, 2 * np.pi, RAY_N, endpoint=False)
    cand = np.flatnonzero(ranges >= 1.5)
    k = int(rng.choice(cand)) if len(cand) else int(np.argmax(ranges))
    return np.array([np.cos(ang[k]), np.sin(ang[k])]), float(ranges[k])

def escape_point(xy, ranges, rng):
    """Recovery waypoint: a short hop into open space, used to break out of a stall."""
    u, free = open_dir(ranges, rng)
    return np.clip(xy + u * min(1.5, max(free - 0.8, 0.3)), -ARENA + .3, ARENA - .3)


# ---------------------------------------------------------------- shared metrics / benchmark harness
def new_result(algo, density, seed):
    return dict(algo=algo, density=density, seed=seed, success=0, collisions=0, stuck=0)

def finish(res, steps, length, replans=0):
    res.update(time_s=round(steps / CTRL_HZ, 2), path_len=round(float(length), 2),
               path_ratio=round(float(length / np.linalg.norm(GOAL - START)), 2), replans=replans)
    return res

def save_results(rows, algo, density):
    out = f"results_{algo}_{density}.csv"
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, rows[0].keys()); w.writeheader(); w.writerows(rows)
    ok = [r for r in rows if r["success"]]
    print(f"success {len(ok) / len(rows):.0%} | collisions {sum(r['collisions'] for r in rows)} | stuck events {sum(r['stuck'] for r in rows)} | "
          f"mean path ratio (successes) {np.mean([r['path_ratio'] for r in ok]) if ok else float('nan'):.2f} | "
          f"saved {out}")

def planner_args():
    ap = argparse.ArgumentParser()
    ap.add_argument("--density", choices=list(DENSITY), default="medium")
    ap.add_argument("--episodes", type=int, default=10)
    ap.add_argument("--wind", type=float, default=0.0, help="gust force scale in N (0 = no wind)")
    ap.add_argument("--gui", action="store_true")
    return ap.parse_args()

def bench(a, algo, episode_fn):
    sim, rows = Sim(gui=a.gui, wind=a.wind), []
    for s in range(a.episodes):
        rows.append(episode_fn(sim, a.density, s)); print(rows[-1])
    save_results(rows, algo, a.density)
    if a.gui:
        input("Done. Press Enter to close the window...")



# ---------------------------------------------------------------- Gymnasium environment (shared by PPO / SAC)
import gymnasium as gym
from gymnasium import spaces

ACT_SCALE = 0.5                  # target offset (m) per unit action; old 0.3 gave only ~1 m/s
TRAIN_MAX_STEPS = 2400           # 50 s per training episode: extreme worlds need longer than the old 25 s
EVAL_MAX_STEPS = 90 * CTRL_HZ    # eval gets the same 90 s the planners get (old limit was 12.5 s)
HIST = (0, 12, 36, 96)           # memory: observation now, 0.25 s, 0.75 s and 2 s ago
BASE = RAY_N + 7                 # 24 ranges + goal dir (2) + goal dist (1) + velocity (2) + previous action (2)
CURRICULUM_STEPS = 250_000       # per env: ramp from easy worlds to the full mix
MIX_START = {"sparse": .35, "medium": .35, "dense": .20, "extreme": .00, "maze": .10}
MIX_END   = {"sparse": .10, "medium": .30, "dense": .25, "extreme": .25, "maze": .10}


class NavEnv(gym.Env):
    """No map, no planner: obs = ranges + goal vector + velocity + previous action, stacked over HIST (a short memory
    so the policy can tell it is going in circles); action = 2D velocity command.
    density="mixed" draws worlds from a curriculum that includes dense AND extreme (the old mix had no extreme).
    random_wind=True draws the wind scale uniformly in [0, wind] each episode."""
    def __init__(self, density="mixed", wind=0.0, random_wind=False, gui=False, rank=0, stuck_stop=True, max_steps=TRAIN_MAX_STEPS):
        super().__init__()
        self.sim = Sim(gui=gui, wind=wind)
        self.density, self.max_wind, self.random_wind = density, wind, random_wind
        self.rank, self.ep, self.total, self.max_steps = rank, 0, 0, max_steps
        self.stuck_stop, self.mon = stuck_stop, StuckMonitor()   # training: stalling is penalized
        self.observation_space = spaces.Box(-1, 1, (BASE * len(HIST),), np.float32)
        self.action_space = spaces.Box(-1, 1, (2,), np.float32)

    def _base(self):
        r = self.sim.sense(self.obs, update_grid=False)
        self.minr = float(r.min())
        d = GOAL - self.obs[0][:2]
        dist = float(np.linalg.norm(d))
        v = self.obs[0][10:12] / 2.0
        return np.clip(np.concatenate([r / RAY_R, d / (dist + 1e-6), [dist / 14.2], v, self.last_act]), -1, 1).astype(np.float32)

    def _obs(self):
        self.hist.append(self._base())
        return np.concatenate([self.hist[-1 - o] for o in HIST])

    def _pick_density(self):
        if self.density != "mixed":
            return self.density
        f = min(1.0, self.total / CURRICULUM_STEPS)
        names = list(MIX_START)
        w = np.array([(1 - f) * MIX_START[n] + f * MIX_END[n] for n in names])
        return str(self.np_random.choice(names, p=w / w.sum()))

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        self.ep += 1
        if seed is None:                              # training seeds never collide with eval seeds 0..N
            seed = 100_000 * (self.rank + 1) + self.ep
        self.sim.wind = self.max_wind * (self.np_random.uniform() if self.random_wind else 1.0)
        self.obs = self.sim.reset(self._pick_density(), int(seed))
        self.t, self.prev = 0, float(np.linalg.norm(GOAL - self.obs[0][:2]))
        self.last_act = np.zeros(2, np.float32)
        self.hist = deque(maxlen=max(HIST) + 1)
        first = self._base()
        for _ in range(max(HIST) + 1):
            self.hist.append(first)
        self.mon.reset()
        return np.concatenate([self.hist[-1 - o] for o in HIST]), {}

    def step(self, act):
        act = np.clip(act, -1, 1).astype(np.float32)
        prev_act = self.last_act
        self.obs = self.sim.fly_to(self.obs, self.obs[0][:2] + ACT_SCALE * act)
        self.t += 1
        self.total += 1
        self.last_act = act
        pos = self.obs[0][:2]
        dist = float(np.linalg.norm(GOAL - pos))
        rew = (self.prev - dist) * 10 - .02            # progress reward + time penalty
        rew -= .02 * float(np.linalg.norm(act - prev_act))   # discourage bang-bang action changes
        self.prev = dist
        crashed = self.sim.crashed()
        oob = bool(np.any(np.abs(pos) > ARENA))
        flipped = bool(abs(self.obs[0][7]) > 1.0 or abs(self.obs[0][8]) > 1.0 or self.obs[0][2] < 0.15)
        success = dist < .3
        obs = self._obs()
        if self.minr < 0.6 and not success:           # stay clear of obstacles before touching them
            rew -= 0.2 * (0.6 - self.minr) / 0.45
        if crashed or oob or flipped:
            rew -= 20
        elif success:
            rew += 40
        term = crashed or oob or success or flipped
        stalled = (not term) and self.stuck_stop and self.mon.update(pos)
        if stalled:
            rew -= 5                                  # no progress for 3 s: penalize and cut the episode short
        trunc = stalled or ((not term) and self.t >= self.max_steps)
        return obs, rew, term, trunc, \
            {"is_success": success, "crashed": crashed, "oob": oob, "stuck": stalled}


def evaluate(algo, model, a):
    """Roll out a trained policy on seeds 0..episodes-1 (same worlds the planners are scored on) with the same
    90 s budget. If the drone stalls for 3 s, the policy is overridden for ~1 s with a push toward open space."""
    env = NavEnv(density=a.density, wind=a.wind, gui=a.gui, stuck_stop=False, max_steps=EVAL_MAX_STEPS)
    rng, rows = np.random.default_rng(0), []
    for s in range(a.episodes):
        obs, _ = env.reset(seed=s)
        res, length, prev = new_result(algo, a.density, s), 0.0, env.obs[0][:2].copy()
        mon, esc, steps, done, info = StuckMonitor(), None, 0, False, {}
        while not done:
            if esc is None and mon.update(env.obs[0][:2]):
                res["stuck"] += 1
                if res["stuck"] > MAX_STUCK:
                    break
                esc = [open_dir(obs[:RAY_N] * RAY_R, rng)[0], CTRL_HZ]
            if esc is None:
                act, _ = model.predict(obs, deterministic=not a.stochastic)
            else:
                act = esc[0]; esc[1] -= 1
                if esc[1] <= 0:
                    esc = None; mon.reset()
            obs, _, term, trunc, info = env.step(act)
            done, steps = term or trunc, steps + 1
            length += np.linalg.norm(env.obs[0][:2] - prev); prev = env.obs[0][:2].copy()
        res["success"], res["collisions"] = int(info.get("is_success", False)), int(info.get("crashed", False))
        rows.append(finish(res, steps, length)); print(rows[-1])
    save_results(rows, algo, a.density)
    if a.gui:
        input("Done. Press Enter to close the window...")

def rl_args(default_steps, default_envs, train_wind, model_name):
    ap = argparse.ArgumentParser(); sp = ap.add_subparsers(dest="cmd", required=True)
    t = sp.add_parser("train")
    t.add_argument("--steps", type=int, default=default_steps)
    t.add_argument("--envs", type=int, default=default_envs, help="parallel simulations")
    t.add_argument("--wind", type=float, default=train_wind, help="max gust scale in N; randomized per episode")
    t.add_argument("--model", default=model_name)
    return ap, sp, t

def add_eval_parser(sp, model_name):
    e = sp.add_parser("eval")
    e.add_argument("--model", default=model_name)
    e.add_argument("--density", choices=list(DENSITY), default="medium")
    e.add_argument("--episodes", type=int, default=10)
    e.add_argument("--wind", type=float, default=0.0)
    e.add_argument("--stochastic", action="store_true", help="sample actions instead of using the mean")
    e.add_argument("--gui", action="store_true")
    return e


# ---------------------------------------------------------------- SAC training / evaluation
def train(a):
    from stable_baselines3 import SAC
    from stable_baselines3.common.callbacks import CheckpointCallback
    from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv
    mk = lambda r: (lambda: NavEnv(density="mixed", wind=a.wind, random_wind=a.wind > 0, rank=r))
    env = (SubprocVecEnv if a.envs > 1 else DummyVecEnv)([mk(i) for i in range(a.envs)])
    ent = a.ent_coef if a.ent_coef.startswith("auto") else float(a.ent_coef)   # "auto" = learn alpha
    model = SAC("MlpPolicy", env, learning_rate=2e-4, buffer_size=1_000_000, learning_starts=20_000,
                batch_size=512, gamma=0.999, tau=0.005, train_freq=1, gradient_steps=a.envs,   # keep 1 update per sample
                ent_coef=ent, policy_kwargs=dict(net_arch=[256, 256]), verbose=1)
    ckpt = CheckpointCallback(save_freq=max(50_000 // a.envs, 1), save_path="./ckpt_sac_v2")
    model.learn(total_timesteps=a.steps, callback=ckpt)   # watch rollout/success_rate in the log
    model.save(a.model)
    print(f"saved {a.model}.zip")

def run_eval(a):
    from stable_baselines3 import SAC
    evaluate("sac", SAC.load(a.model), a)


if __name__ == "__main__":
    ap, sp, t = rl_args(800_000, 2, 0.02, "sac_drone")
    t.add_argument("--ent-coef", default="auto", help="'auto' (learned), 'auto_0.1' (learned, init 0.1) or a fixed float")
    add_eval_parser(sp, "sac_drone")
    a = ap.parse_args()
    train(a) if a.cmd == "train" else run_eval(a)
