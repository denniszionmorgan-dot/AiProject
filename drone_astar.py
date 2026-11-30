"""
CS 3793 drone navigation, method 1/5: A* path planning with reactive replanning.

Pipeline: ray-cast sensing -> occupancy grid built online -> A* over the grid -> PID waypoint following.
The drone starts with an empty (unknown) map. Unknown space is assumed free, so the first path is
optimistic; whenever newly sensed obstacles block the upcoming waypoints, it replans from where it is.
If it makes no progress for 3 s it hops into open space and replans around the spot where it stalled.

Usage:
  python drone_astar.py --density medium --episodes 10 [--gui] [--wind 0.02]
"""
import heapq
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
        """Count every unrecoverable state as a failed episode, not only a contact with an obstacle:
        a flipped drone, a drone that fell to the floor, and a drone that left the arena are all crashes."""
        if self.crashed():
            return True
        pos, quat = p.getBasePositionAndOrientation(self.env.DRONE_IDS[0], physicsClientId=self.cid)
        roll, pitch, _ = p.getEulerFromQuaternion(quat)
        return bool(pos[2] < .15 or abs(roll) > 1.0 or abs(pitch) > 1.0
                    or abs(pos[0]) > ARENA or abs(pos[1]) > ARENA)


# ---------------------------------------------------------------- stuck detection / recovery helpers
def blocked(grid, i, j):
    """Occupied if out of bounds, within the arena boundary margin, or within 1 cell of a known obstacle."""
    if not (0 <= i < N and 0 <= j < N):
        return True
    if i < 2 or j < 2 or i >= N - 2 or j >= N - 2:   # 0.5 m geofence margin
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



# ---------------------------------------------------------------- A* on the self-built map
def free_cell(grid, n, s):
    """Near the drone's own cell only truly occupied cells block, so a drone that drifted close to an
    obstacle can still plan its way out instead of finding every neighbour inflated-blocked."""
    if max(abs(n[0] - s[0]), abs(n[1] - s[1])) <= 2:
        return 0 <= n[0] < N and 0 <= n[1] < N and grid[n] != 2
    return not blocked(grid, *n)

def tight_cell(grid, n):
    """Fallback when the normal (1-cell inflated) map has no route: only cells known to be occupied block.
    The Crazyflie is ~0.1 m across, so it can squeeze through gaps the inflated map treats as walls."""
    return 0 <= n[0] < N and 0 <= n[1] < N and grid[n] != 2

def astar(grid, s, g, penalty=None, tight=False):
    """penalty: extra cost per cell, raised around places where the drone previously got stuck.
    Unknown cells get a small extra cost so the planner prefers corridors it has actually sensed
    instead of repeatedly betting on unseen space; diagonals may not cut through obstacle corners."""
    pq, cost, par, closed = [(0, s)], {s: 0}, {}, set()
    free = (lambda n: tight_cell(grid, n)) if tight else (lambda n: free_cell(grid, n, s))
    while pq:
        _, c = heapq.heappop(pq)
        if c in closed:
            continue
        closed.add(c)
        if c == g:
            out = [c]
            while c in par:
                c = par[c]; out.append(c)
            return out[::-1]
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                n = (c[0] + di, c[1] + dj)
                if (di == 0 and dj == 0) or not free(n):
                    continue
                if di and dj and (not free((c[0] + di, c[1])) or not free((c[0], c[1] + dj))):
                    continue                                  # no diagonal corner cutting
                unknown = 0.35 if grid[n] == 0 else 0.0
                nc = cost[c] + math.hypot(di, dj) + unknown + (0.0 if penalty is None else penalty[n])
                if nc < cost.get(n, 1e9):
                    cost[n], par[n] = nc, c
                    heapq.heappush(pq, (nc + math.hypot(g[0] - n[0], g[1] - n[1]), n))
    return None

TIGHT_FALLBACK = True
CLEAR_W, CLEAR_R = 1.5, 2

def clearance_cost(grid, w=CLEAR_W, r=CLEAR_R):
    """Soft cost on free cells within r cells of a known obstacle, so A* prefers paths that keep a margin
    instead of hugging the (already inflated) obstacle edge, where a PID drone that cuts corners clips them."""
    occ = np.pad(grid == 2, r)
    near = np.zeros((N, N), bool)
    for di in range(2 * r + 1):
        for dj in range(2 * r + 1):
            near |= occ[di:di + N, dj:dj + N]
    return w * near

def plan(grid, pos, penalty=None):
    extra = clearance_cost(grid) if CLEAR_W > 0 else 0.0
    penalty = extra + (0.0 if penalty is None else penalty)
    c = astar(grid, w2g(*pos[:2]), w2g(*GOAL), penalty)
    if c is None and TIGHT_FALLBACK:
        c = astar(grid, w2g(*pos[:2]), w2g(*GOAL), clearance_cost(grid, 1.0, 1), tight=True)
    return None if c is None else [g2w(*q) for q in c[1:]]

LOOK_NEAR, NEAR_D = 1, 1.0

def seg_free(grid, a, b, origin=None):
    """Check the whole segment, not only its waypoint cells: a PID drone cutting a corner can
    clip an obstacle even when both endpoints are in free cells. Cells within 0.5 m of `origin`
    are ignored so a drone that drifted close to an obstacle can still validate its way out."""
    n = max(2, int(np.linalg.norm(np.asarray(b) - np.asarray(a)) / (CELL / 2)))
    for t in np.linspace(0, 1, n):
        pt = np.asarray(a) + t * (np.asarray(b) - np.asarray(a))
        if origin is not None and np.linalg.norm(pt - origin) < .5:
            continue
        if blocked(grid, *w2g(*pt)):
            return False
    return True

def path_ok(grid, pos, path):
    """Is the next stretch of the current path still collision-free on the updated map?"""
    pts = [np.asarray(pos, float)] + [np.asarray(q, float) for q in path[:15]]
    return all(seg_free(grid, a, b, origin=pos) for a, b in zip(pts[:-1], pts[1:]))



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
    """Last metre: aim a little PAST the goal. The PID's pull is very weak for errors of a few cm, so a drone
    told to hover exactly on the goal tends to settle ~0.2-0.4 m short of it, just outside the 0.3 m success radius."""
    d = GOAL - pos
    n = float(np.linalg.norm(d))
    return GOAL + 0.4 * d / n if n < 1.0 else tgt

def safe_reach(minr, goal_dist):
    """Slow the follower down as obstacles get close. The old fixed 0.8 m carrot made the PID tilt hard even
    in a narrow gap, which is where most A* collisions happened."""
    if goal_dist < 1.0:
        return max(0.4, min(MAX_REACH, minr))             # never crawl in the final metre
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
    res = new_result("astar", density, seed)
    mon, esc, penalty, minr = StuckMonitor(), None, np.zeros((N, N)), RAY_R
    for k in range(max_s * CTRL_HZ):
        pos = obs[0][:3]
        if k % 6 == 0:                                   # sense ~8 Hz
            minr = sim.sense(obs).min()
        reach = safe_reach(minr, float(np.linalg.norm(GOAL - pos[:2])))
        stalled = mon.update(pos[:2])
        if esc is None and (stalled or fails >= 3):      # no progress for 3 s, or no route found 3x in a row
            res["stuck"] += 1
            if res["stuck"] > MAX_STUCK:
                break
            i, j = w2g(*pos[:2])
            penalty[max(i - 4, 0):i + 5, max(j - 4, 0):j + 5] += 4.0   # make A* avoid this spot next time
            esc = [escape_point(pos[:2], sim.sense(obs), rng), k + 2 * CTRL_HZ]
            path, fails = None, 0
            mon.reset()
        if esc is not None:                              # recovery hop into open space
            obs = sim.fly_to(obs, esc[0], reach=max(reach, 0.5))
            if np.linalg.norm(obs[0][:2] - esc[0]) < .3 or k >= esc[1]:
                esc = None; mon.reset()
        else:
            if k % 6 == 0 and (not path or not path_ok(sim.grid, pos[:2], path)):
                path = plan(sim.grid, pos, penalty); replans += 1
                fails = fails + 1 if not path else 0
            if not path:
                obs = sim.fly_to(obs, pos[:2], reach=reach)   # hover and keep sensing
            else:
                tgt = follow(path, pos[:2], look=LOOK_NEAR if minr < NEAR_D else 2)
                obs = sim.fly_to(obs, final_carrot(pos[:2], tgt), reach=reach)
        length += np.linalg.norm(obs[0][:2] - prev); prev = obs[0][:2].copy()
        if sim.failed():
            res["collisions"] = 1; break
        if np.linalg.norm(obs[0][:2] - GOAL) < .3:
            res["success"] = 1; break
    return finish(res, k + 1, length, replans)


if __name__ == "__main__":
    bench(planner_args(), "astar", run_episode)
