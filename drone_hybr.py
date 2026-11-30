"""
CS 3793 drone navigation, method 5/5: hybrid PPO + RRT.

The planner keeps RRT's hard safety guarantee (every tree edge and every shortcut is checked against the
occupancy grid) but lets a trained PPO policy cut the tree's randomness. Uniform RRT wastes most samples on
space that is irrelevant to the goal; here the policy proposes directed jumps from promising tree nodes,
so the tree reaches the goal with far fewer nodes and a much shorter initial path. The validated RRT route
is then flown exactly, so the learned policy can shrink and straighten the tree without ever being able to
steer the drone through an unchecked gap. If no route exists yet the drone hovers and resamples instead of
trusting an unvalidated learned action.

The PPO model is the one produced by drone_ppo.py (`ppo_drone.zip` by default). If the model is missing the
script degrades to a normal RRT, so the benchmark can still run.

Usage:
  python drone_hybr.py --density medium --episodes 10 [--gui] [--wind 0.02] [--model ppo_drone.zip]
"""
import argparse, csv, time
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
LEVELS = (2, 1, 0)
MAX_REACH = 0.8
MAX_STUCK = 0
HIST = (0, 12, 36, 96)                     # must match drone_ppo.py: now, 0.25 s, 0.75 s, 2 s


def w2g(x, y):
    return int((x + ARENA) / CELL), int((y + ARENA) / CELL)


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

    def fly_to(self, obs, xy, reach=MAX_REACH):
        d = np.asarray(xy, float) - obs[0][:2]               # cap how far ahead of the drone the target may be:
        n = float(np.linalg.norm(d))                         # the PID has no limit on position error, so a target
        if n > reach:                                        # >~1 m away commands a tilt steep enough to flip it
            xy = obs[0][:2] + d * (reach / n)                # reach is reduced near obstacles to slow down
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

    def failed(self):
        """Contact with an obstacle, a flip, a fall, or leaving the arena all end the episode as a failure."""
        if self.crashed():
            return True
        pos, quat = p.getBasePositionAndOrientation(self.env.DRONE_IDS[0], physicsClientId=self.cid)
        roll, pitch, _ = p.getEulerFromQuaternion(quat)
        return bool(pos[2] < .15 or abs(roll) > 1.0 or abs(pitch) > 1.0
                    or abs(pos[0]) > ARENA or abs(pos[1]) > ARENA)


# ---------------------------------------------------------------- stuck detection / recovery helpers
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
    ang = np.linspace(0, 2 * np.pi, RAY_N, endpoint=False)
    cand = np.flatnonzero(ranges >= 1.5)
    k = int(rng.choice(cand)) if len(cand) else int(np.argmax(ranges))
    return np.array([np.cos(ang[k]), np.sin(ang[k])]), float(ranges[k])


def escape_point(xy, ranges, rng):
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
    trees = [r["tree_nodes"] for r in rows if "tree_nodes" in r]
    print(f"success {len(ok) / len(rows):.0%} | collisions {sum(r['collisions'] for r in rows)} | stuck events {sum(r['stuck'] for r in rows)} | "
          f"mean path ratio (successes) {np.mean([r['path_ratio'] for r in ok]) if ok else float('nan'):.2f} | "
          f"mean tree nodes {np.mean(trees):.0f} | saved {out}" if trees else
          f"success {len(ok) / len(rows):.0%} | collisions {sum(r['collisions'] for r in rows)} | stuck events {sum(r['stuck'] for r in rows)} | "
          f"mean path ratio (successes) {np.mean([r['path_ratio'] for r in ok]) if ok else float('nan'):.2f} | saved {out}")


def planner_args():
    ap = argparse.ArgumentParser()
    ap.add_argument("--density", choices=list(DENSITY), default="medium")
    ap.add_argument("--episodes", type=int, default=10)
    ap.add_argument("--wind", type=float, default=0.0, help="gust force scale in N (0 = no wind)")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--model", default="ppo_drone.zip", help="PPO model used to bias the RRT")
    ap.add_argument("--no-ppo", action="store_true", help="run plain RRT (useful as an ablation)")
    ap.add_argument("--ppo-bias", type=float, default=0.35, help="fraction of samples proposed by PPO")
    ap.add_argument("--max-s", type=float, default=90.0)
    return ap.parse_args()


def bench(a, algo, episode_fn):
    sim, rows = Sim(gui=a.gui, wind=a.wind), []
    for s in range(a.episodes):
        rows.append(episode_fn(sim, a.density, s)); print(rows[-1])
    save_results(rows, algo, a.density)
    if a.gui:
        input("Done. Press Enter to close the window...")


# ---------------------------------------------------------------- PPO policy wrapper
class Policy:
    """Wraps the SB3 PPO policy with two observation builders:
    - synthetic grid observation for arbitrary RRT nodes (ranges ray-marched on the occupancy grid)
    - the real stacked observation used during execution
    Predictions are cached per grid cell because RRT asks for the same nodes repeatedly."""
    def __init__(self, path):
        self.model, self.obs_size, self.cache = None, None, {}
        if not path:
            return
        try:
            from stable_baselines3 import PPO
            self.model = PPO.load(path)
            self.obs_size = int(np.prod(self.model.observation_space.shape))
            print(f"[hybr] loaded {path} (obs {self.obs_size})")
        except Exception as e:
            print(f"[hybr] no PPO model ({e}); falling back to plain RRT")

    def _predict(self, obs):
        if self.model is None or obs.size != self.obs_size:
            return None
        try:
            act, _ = self.model.predict(obs.astype(np.float32), deterministic=True)
            return np.asarray(act, float).reshape(-1)
        except Exception:
            return None

    def begin_tree(self):
        self.cache.clear()

    def direction(self, grid, xy):
        """Unit direction the policy would fly from (x, y), using a synthetic grid sensor."""
        if self.model is None:
            return None
        key = w2g(*xy)
        if key in self.cache:
            return self.cache[key]
        r = grid_ranges(grid, xy)
        d = GOAL - np.asarray(xy, float)
        dist = float(np.linalg.norm(d))
        base = np.clip(np.concatenate([r / RAY_R, d / (dist + 1e-6), [dist / 14.2],
                                       np.zeros(2), np.zeros(2)]), -1, 1).astype(np.float32)
        act = self._predict(np.tile(base, len(HIST)))
        u = None
        if act is not None:
            n = float(np.linalg.norm(act[:2]))
            if n > 1e-3:
                u = act[:2] / n
        self.cache[key] = u
        return u


def grid_ranges(grid, xy, step=0.075):
    """Ray-march the occupancy grid instead of PyBullet: the same 24-ray layout the policy was trained on."""
    ang = np.linspace(0, 2 * np.pi, RAY_N, endpoint=False)
    out = np.full(RAY_N, RAY_R)
    for k, a in enumerate(ang):
        ux, uy = np.cos(a), np.sin(a)
        d = .1
        while d < RAY_R:
            i, j = w2g(xy[0] + d * ux, xy[1] + d * uy)
            if not (0 <= i < N and 0 <= j < N) or grid[i, j] == 2:
                break
            d += step
        out[k] = min(d, RAY_R)
    return out


# ---------------------------------------------------------------- RRT on the self-built map
def cell_blocked(grid, i, j, lvl):
    if not (0 <= i < N and 0 <= j < N):
        return True
    if i < 2 or j < 2 or i >= N - 2 or j >= N - 2:      # arena boundary margin
        return True
    return bool((grid[max(i - lvl, 0):i + lvl + 1, max(j - lvl, 0):j + lvl + 1] == 2).any())


def seg_free(grid, a, b, origin=None, lvl=1):
    for t in np.linspace(0, 1, max(2, int(np.linalg.norm(np.asarray(b) - np.asarray(a)) / (CELL / 2)))):
        pt = np.asarray(a) + t * (np.asarray(b) - np.asarray(a))
        if origin is not None and np.linalg.norm(pt - origin) < .5:
            continue
        if cell_blocked(grid, *w2g(*pt), lvl):
            return False
    return True


def shortcut(grid, s, path, rng, lvl=1, iters=80):
    """Random shortcutting, identical to the plain RRT post-processing: replace a random span of the path by a
    straight segment whenever that segment is collision-free. Keeping this conservative (no greedy pass) makes
    the hybrid route as safe as RRT's while the PPO sampler is what cuts tree size."""
    pts = [np.array(s, float)] + [np.array(q, float) for q in path]
    for _ in range(iters):
        if len(pts) < 3:
            break
        i, j = sorted(rng.choice(len(pts), 2, replace=False))
        if j - i >= 2 and seg_free(grid, pts[i], pts[j], origin=pts[0], lvl=lvl):
            pts = pts[:i + 1] + pts[j:]
    return pts[1:]


def densify(s, path, spacing=CELL):
    out, a = [], np.array(s, float)
    for b in path:
        m = max(1, int(np.ceil(np.linalg.norm(b - a) / spacing)))
        out += [a + (b - a) * t / m for t in range(1, m + 1)]
        a = b
    return out


def rrt_hybrid(grid, s, rng, pol, max_iters=4000, step=0.5, goal_bias=0.15, ppo_bias=0.35,
               lvl=1, stats=None):
    """RRT whose sampler is partly the learned policy. A PPO proposal is a directed sample from a promising
    tree node (usually the frontier node closest to the goal); the tree extends one RRT step toward it and
    every edge is checked on the inflated grid. The policy changes WHERE the tree explores, never whether an
    edge is safe, so the flown route inherits the RRT baseline's guarantees while the biased samples reach
    the goal with fewer nodes. Nodes pick the cheapest collision-free parent among their nearest neighbours
    (RRT* parent selection), which further shortens the initial tree."""
    s = np.array(s, float)
    nodes, par, costs = [s], [-1], [0.0]
    ppo_calls, ppo_ok = 0, 0
    if pol is not None:
        pol.begin_tree()
    for it in range(max_iters):
        kind = rng.random()
        r = None
        if kind < goal_bias:
            r = GOAL
        elif pol is not None and kind < goal_bias + ppo_bias and ppo_calls < 500:
            arr = np.asarray(nodes)
            if rng.random() < .65:                            # grow from the frontier closest to the goal
                base = nodes[int(np.argmin(np.linalg.norm(arr - GOAL, axis=1)))]
            else:
                base = nodes[int(rng.integers(len(nodes)))]
            u = pol.direction(grid, base)
            ppo_calls += 1
            if u is not None:
                length = rng.uniform(step * 1.2, 2.0)         # target lies beyond one step: growth follows u
                perp = np.array([-u[1], u[0]])
                r = np.clip(base + u * length + perp * rng.normal(0, .25), -ARENA + .2, ARENA - .2)
                ppo_ok += 1
        if r is None:
            r = rng.uniform(-ARENA, ARENA, 2)

        dists = np.linalg.norm(np.asarray(nodes) - r, axis=1)
        k = int(np.argmin(dists))
        d = r - nodes[k]
        new = nodes[k] + d / (np.linalg.norm(d) + 1e-9) * min(step, np.linalg.norm(d))
        if not seg_free(grid, nodes[k], new, origin=s, lvl=lvl):
            continue
        cand = np.argsort(dists)[:4]                          # cheapest nearby parent
        best, best_cost = None, 1e18
        for idx in cand:
            c = costs[int(idx)] + float(np.linalg.norm(nodes[int(idx)] - new))
            if c < best_cost and seg_free(grid, nodes[int(idx)], new, origin=s, lvl=lvl):
                best, best_cost = int(idx), c
        if best is None:
            continue
        nodes.append(new); par.append(best); costs.append(best_cost)
        if np.linalg.norm(new - GOAL) < step and seg_free(grid, new, GOAL, origin=s, lvl=lvl):
            out, i = [GOAL], len(nodes) - 1
            while i >= 0:
                out.append(nodes[i]); i = par[i]
            path = densify(s, shortcut(grid, s, out[::-1][1:], rng, lvl, iters=80))
            if stats is not None:
                stats.update(nodes=len(nodes), iters=it + 1, found=True, ppo_calls=ppo_calls, ppo_ok=ppo_ok)
            return path
    if stats is not None:
        stats.update(nodes=len(nodes), iters=max_iters, found=False, ppo_calls=ppo_calls, ppo_ok=ppo_ok)
    return None


def path_ok(grid, pos, path, lvl=1):
    pts = [np.asarray(pos, float)] + list(path[:12])
    return all(seg_free(grid, a, b, origin=pos, lvl=lvl) for a, b in zip(pts[:-1], pts[1:]))


def follow(path, pos, look=2):
    if not path:
        return np.asarray(pos, float)
    d = np.linalg.norm(np.asarray(path[:25]) - pos, axis=1)
    del path[:int(np.argmin(d))]
    while len(path) > 1 and np.linalg.norm(path[0] - pos) < .3:
        path.pop(0)
    return path[min(look, len(path) - 1)]


def final_carrot(pos, tgt):
    d = GOAL - pos
    n = float(np.linalg.norm(d))
    return GOAL + 0.4 * d / n if n < 1.0 else tgt


def safe_reach(minr, goal_dist):
    if goal_dist < 1.0:
        return max(0.4, min(MAX_REACH, minr))
    if minr < 0.65:
        return 0.28
    if minr < 1.2:
        return 0.45
    return MAX_REACH


# ---------------------------------------------------------------- one evaluation episode
def run_episode(sim, density, seed, pol, ppo_bias=.35, max_s=90.0):
    obs = sim.reset(density, seed)
    rng = np.random.default_rng(seed)
    ranges = sim.sense(obs)
    path, replans, fails, length, prev, k = None, 0, 0, 0.0, obs[0][:2].copy(), 0
    res, tree_nodes, ppo_samples = new_result("hybr", density, seed), 0, 0
    mon, esc, minr, lvl = StuckMonitor(), None, RAY_R, 1
    for k in range(int(max_s * CTRL_HZ)):
        pos = obs[0][:3]
        if k % 6 == 0:                                   # update the map at ~8 Hz
            ranges = sim.sense(obs)
            minr = float(ranges.min())
        else:
            ranges = sim.sense(obs, update_grid=False)
        reach = safe_reach(minr, float(np.linalg.norm(GOAL - pos[:2])))

        stalled = mon.update(pos[:2])
        if esc is None and (stalled or fails >= 3):
            res["stuck"] += 1
            if res["stuck"] > MAX_STUCK:
                break
            esc = [escape_point(pos[:2], sim.sense(obs), rng), k + 2 * CTRL_HZ]
            path, fails = None, 0
            mon.reset()

        if esc is not None:                              # last-resort random hop into open space
            obs = sim.fly_to(obs, esc[0], reach=max(reach, 0.5))
            if np.linalg.norm(obs[0][:2] - esc[0]) < .3 or k >= esc[1]:
                esc = None; mon.reset()
        else:
            if k % 6 == 0 and (not path or not path_ok(sim.grid, pos[:2], path, lvl)):
                path, replans, found_lvl = None, replans + 1, 1
                for lv in LEVELS:
                    st = {}
                    path = rrt_hybrid(sim.grid, pos[:2], rng, pol, lvl=lv, ppo_bias=ppo_bias, stats=st)
                    tree_nodes += st.get("nodes", 0)
                    ppo_samples += st.get("ppo_calls", 0)
                    if path is not None:
                        found_lvl = lv
                        break
                lvl = found_lvl
                fails = fails + 1 if not path else 0

            if not path:
                obs = sim.fly_to(obs, pos[:2], reach=reach)   # hover, sense more, try sampling again
            else:                                        # validated RRT route is the sole flight authority
                tgt = follow(path, pos[:2], look=1 if minr < 1.0 else 2)
                obs = sim.fly_to(obs, final_carrot(pos[:2], tgt), reach=reach)
        length += np.linalg.norm(obs[0][:2] - prev); prev = obs[0][:2].copy()
        if sim.failed():
            res["collisions"] = 1; break
        if np.linalg.norm(obs[0][:2] - GOAL) < .3:
            res["success"] = 1; break
    res["tree_nodes"] = tree_nodes
    res["ppo_samples"] = ppo_samples
    return finish(res, k + 1, length, replans)


if __name__ == "__main__":
    a = planner_args()
    pol = None if a.no_ppo else Policy(a.model)
    bench(a, "hybr", lambda sim, density, seed: run_episode(sim, density, seed, pol, a.ppo_bias, a.max_s))
