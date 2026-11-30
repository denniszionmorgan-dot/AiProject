"""
CS 3793 drone navigation, method 2/5: RRT sampling-based planning.

Pipeline: ray-cast sensing -> occupancy grid built online -> RRT tree grown by random sampling until it
reaches the goal -> PID waypoint following along the resulting path.
Sampling continues (up to a large budget, with retries) until a collision-free path exists. Because the
map is only partially known, the drone re-grows a new tree from its current position if new sensor data
shows that the upcoming part of the path is blocked. If it makes no progress for 3 s, it hops
into open space and re-samples from there.

Usage:
  python drone_rrt.py --density medium --episodes 10 [--gui] [--wind 0.02]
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
LEVELS = (2, 1, 0)
MAX_REACH = 0.8   # m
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
def blocked(grid, i, j):
    """Occupied if out of bounds, within the 0.5 m boundary margin, or near a known obstacle."""
    if not (0 <= i < N and 0 <= j < N):
        return True
    if i < 2 or j < 2 or i >= N - 2 or j >= N - 2:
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



# ---------------------------------------------------------------- RRT on the self-built map
def cell_blocked(grid, i, j, lvl):
    """lvl = obstacle inflation in cells: 2 = comfortable margin, 1 = normal, 0 = squeeze (occupied cells only)."""
    if not (0 <= i < N and 0 <= j < N):
        return True
    if i < 2 or j < 2 or i >= N - 2 or j >= N - 2:      # arena boundary margin
        return True
    return bool((grid[max(i - lvl, 0):i + lvl + 1, max(j - lvl, 0):j + lvl + 1] == 2).any())

def seg_free(grid, a, b, origin=None, lvl=1):
    """Straight segment a->b is free. Cells within 0.5 m of `origin` (the drone itself) are ignored so a
    drone that drifted close to an obstacle can still plan its way out."""
    for t in np.linspace(0, 1, max(2, int(np.linalg.norm(b - a) / (CELL / 2)))):
        pt = a + t * (b - a)
        if origin is not None and np.linalg.norm(pt - origin) < .5:
            continue
        if cell_blocked(grid, *w2g(*pt), lvl):
            return False
    return True

def shortcut(grid, s, path, rng, lvl=1, iters=80):
    """Random shortcutting: a raw RRT path zig-zags through the random tree. Repeatedly pick two points on it and
    replace everything between them by a straight segment when that segment is collision-free."""
    pts = [np.array(s, float)] + [np.array(q, float) for q in path]
    for _ in range(iters):
        if len(pts) < 3:
            break
        i, j = sorted(rng.choice(len(pts), 2, replace=False))
        if j - i >= 2 and seg_free(grid, pts[i], pts[j], origin=pts[0], lvl=lvl):
            pts = pts[:i + 1] + pts[j:]
    return pts[1:]

def densify(s, path, spacing=CELL):
    """Resample the path every 0.25 m (like the A* grid path) so the follower always has a waypoint close by."""
    out, a = [], np.array(s, float)
    for b in path:
        m = max(1, int(np.ceil(np.linalg.norm(b - a) / spacing)))
        out += [a + (b - a) * t / m for t in range(1, m + 1)]
        a = b
    return out

def rrt(grid, s, rng, max_iters=4000, step=0.5, goal_bias=0.15, lvl=1, stats=None):
    """Grow a tree from s by sampling random points (15% biased to the goal) until it connects to GOAL.
    `stats` optionally reports the tree size."""
    s = np.array(s, float)
    nodes, par = [s], [-1]
    for it in range(max_iters):
        r = GOAL if rng.random() < goal_bias else rng.uniform(-ARENA, ARENA, 2)
        k = int(np.argmin(np.linalg.norm(np.asarray(nodes) - r, axis=1)))   # nearest tree node
        d = r - nodes[k]
        new = nodes[k] + d / (np.linalg.norm(d) + 1e-9) * min(step, np.linalg.norm(d))
        if not seg_free(grid, nodes[k], new, origin=s, lvl=lvl):
            continue
        nodes.append(new); par.append(k)
        if np.linalg.norm(new - GOAL) < step and seg_free(grid, new, GOAL, origin=s, lvl=lvl):
            out, i = [GOAL], len(nodes) - 1
            while i >= 0:
                out.append(nodes[i]); i = par[i]
            path = densify(s, shortcut(grid, s, out[::-1][1:], rng, lvl))
            if stats is not None:
                stats.update(nodes=len(nodes), iters=it + 1, found=True)
            return path
    if stats is not None:
        stats.update(nodes=len(nodes), iters=max_iters, found=False)
    return None

def path_ok(grid, pos, path, lvl=1):
    pts = [pos] + list(path[:12])
    return all(seg_free(grid, a, b, origin=pos, lvl=lvl) for a, b in zip(pts[:-1], pts[1:]))



def follow(path, pos, look=2):
    """Drop every waypoint the drone has already passed (nearest-point projection, not just 'within 0.3 m'),
    then aim `look` waypoints ahead. The old rule only popped path[0] when the drone was within 0.3 m of it, so a
    waypoint that the drone overshot or cut past stayed at the head of the list forever and the drone hovered
    on the next one -> false 'stuck'."""
    if not path:
        return np.asarray(pos, float)
    d = np.linalg.norm(np.asarray(path[:25]) - pos, axis=1)
    del path[:int(np.argmin(d))]
    while len(path) > 1 and np.linalg.norm(path[0] - pos) < .3:
        path.pop(0)
    return path[min(look, len(path) - 1)]

def final_carrot(pos, tgt):
    """Last metre: aim a little PAST the goal (the PID's pull is too weak at a few cm of error, so the drone would
    otherwise settle ~0.2-0.4 m short, just outside the 0.3 m success radius)."""
    d = GOAL - pos
    n = float(np.linalg.norm(d))
    return GOAL + 0.4 * d / n if n < 1.0 else tgt

def safe_reach(minr, goal_dist):
    """Reduce the carrot length in narrow gaps: the fixed 0.8 m target made the PID accelerate into obstacles."""
    if goal_dist < 1.0:
        return max(0.4, min(MAX_REACH, minr))
    if minr < 0.65:
        return 0.28
    if minr < 1.2:
        return 0.45
    return MAX_REACH

# ---------------------------------------------------------------- one evaluation episode
def run_episode(sim, density, seed, max_s=90):
    obs = sim.reset(density, seed)
    rng = np.random.default_rng(seed)
    path, replans, fails, length, prev, k = None, 0, 0, 0.0, obs[0][:2].copy(), 0
    res, tree_nodes = new_result("rrt", density, seed), 0
    mon, esc, minr, lvl = StuckMonitor(), None, RAY_R, 1
    for k in range(max_s * CTRL_HZ):
        pos = obs[0][:3]
        if k % 6 == 0:                                   # sense ~8 Hz
            minr = sim.sense(obs).min()
        reach = safe_reach(minr, float(np.linalg.norm(GOAL - pos[:2])))
        stalled = mon.update(pos[:2])
        if esc is None and (stalled or fails >= 3):      # no progress for 3 s, or sampling failed 3x in a row
            res["stuck"] += 1
            if res["stuck"] > MAX_STUCK:
                break
            esc = [escape_point(pos[:2], sim.sense(obs), rng), k + 2 * CTRL_HZ]
            path, fails = None, 0
            mon.reset()
        if esc is not None:                              # recovery hop into open space, then re-sample
            obs = sim.fly_to(obs, esc[0], reach=max(reach, 0.5))
            if np.linalg.norm(obs[0][:2] - esc[0]) < .3 or k >= esc[1]:
                esc = None; mon.reset()
        else:
            if k % 6 == 0 and (not path or not path_ok(sim.grid, pos[:2], path, lvl)):
                path, replans = None, replans + 1
                for lvl in LEVELS:                       # comfortable margin first, squeeze through gaps last
                    st = {}
                    path = rrt(sim.grid, pos[:2], rng, lvl=lvl, stats=st)
                    tree_nodes += st.get("nodes", 0)
                    if path is not None:
                        break
                fails = fails + 1 if path is None else 0
                if path is None:
                    lvl = 1
            if not path:
                obs = sim.fly_to(obs, pos[:2], reach=reach)   # hover, sense more, try sampling again
            else:
                tgt = follow(path, pos[:2], look=1 if minr < 1.0 else 2)
                obs = sim.fly_to(obs, final_carrot(pos[:2], tgt), reach=reach)
        length += np.linalg.norm(obs[0][:2] - prev); prev = obs[0][:2].copy()
        if sim.failed():
            res["collisions"] = 1; break
        if np.linalg.norm(obs[0][:2] - GOAL) < .3:
            res["success"] = 1; break
    res["tree_nodes"] = tree_nodes
    return finish(res, k + 1, length, replans)


if __name__ == "__main__":
    bench(planner_args(), "rrt", run_episode)
