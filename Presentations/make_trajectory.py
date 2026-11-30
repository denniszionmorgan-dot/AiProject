"""Replay one extreme seed with RRT and the PPO-guided hybrid and plot both flown paths."""
import csv
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

NAVY = "#0A1628"
CARD = "#0E2038"
CYAN = "#22D3EE"
ORANGE = "#F59E0B"
WHITE = "#F8FAFC"
MUTED = "#94A3B8"
GRID = "#1E3A5F"
BOX = "#334155"
BOX_EDGE = "#64748B"

plt.rcParams.update({
    "font.family": "Segoe UI",
    "text.color": WHITE,
    "axes.labelcolor": MUTED,
    "xtick.color": MUTED,
    "ytick.color": MUTED,
    "axes.edgecolor": GRID,
    "axes.facecolor": "none",
    "figure.facecolor": "none",
    "savefig.facecolor": "none",
})

DENSITY = "extreme"
SEED = 2


def boxes_for(mod):
    rng = np.random.default_rng(SEED)
    boxes = []
    while len(boxes) < mod.DENSITY[DENSITY]:
        c = rng.uniform(-mod.ARENA + .5, mod.ARENA - .5, 2)
        half = rng.uniform(.2, .5, 2)
        if np.linalg.norm(c - mod.START) < 1.5 or np.linalg.norm(c - mod.GOAL) < 1.5:
            continue
        boxes.append((float(c[0]), float(c[1]), float(half[0]), float(half[1])))
    return boxes


def run_with_trace(mod, policy=None):
    trace = []
    orig = mod.Sim.fly_to

    def rec(self, obs, xy, reach=0.8):
        out = orig(self, obs, xy, reach)
        trace.append((float(out[0][0]), float(out[0][1])))
        return out

    mod.Sim.fly_to = rec
    sim = mod.Sim(gui=False, wind=0.0)
    try:
        if policy is not None:
            res = mod.run_episode(sim, DENSITY, SEED, policy, 0.35, 90.0)
        else:
            res = mod.run_episode(sim, DENSITY, SEED)
    finally:
        mod.Sim.fly_to = orig
        sim.env.close()
    return res, trace


import drone_hybr as hybr
import drone_rrt as rrt

print("running hybrid seed", SEED)
pol = hybr.Policy("ppo_drone.zip")
hres, htrace = run_with_trace(hybr, pol)
print("hybrid", hres, "points", len(htrace))

print("running plain RRT seed", SEED)
rres, rtrace = run_with_trace(rrt)
print("rrt", rres, "points", len(rtrace))

boxes = boxes_for(hybr)
htrace = np.asarray(htrace, float)
rtrace = np.asarray(rtrace, float)
np.savez("Presentations/trajectory_data.npz",
         boxes=np.array(boxes), htrace=np.array(htrace), rtrace=np.array(rtrace),
         hsuccess=hres["success"], rsuccess=rres["success"],
         hratio=hres["path_ratio"], rratio=rres["path_ratio"],
         htime=hres["time_s"], rtime=rres["time_s"])

fig, ax = plt.subplots(figsize=(8.6, 6.2), dpi=220)
for (cx, cy, hx, hy) in boxes:
    ax.add_patch(Rectangle((cx - hx, cy - hy), 2 * hx, 2 * hy,
                           facecolor=BOX, edgecolor=BOX_EDGE, linewidth=.8, alpha=.95))
ax.plot(rtrace[:, 0], rtrace[:, 1], color=ORANGE, linewidth=2.6, alpha=.95,
        label=f"RRT   —   {rres['path_ratio']:.2f}x, {rres['time_s']:.1f} s")
ax.plot(htrace[:, 0], htrace[:, 1], color=CYAN, linewidth=2.8,
        label=f"Hybrid — {hres['path_ratio']:.2f}x, {hres['time_s']:.1f} s")
ax.scatter([-4], [-4], s=150, color=CYAN, edgecolor=NAVY, zorder=6)
ax.scatter([4], [4], s=190, facecolor="none", edgecolor=ORANGE, linewidth=2.4, zorder=6)
ax.annotate("start", (-4, -4), xytext=(8, -14), textcoords="offset points", color=MUTED, fontsize=10)
ax.annotate("goal", (4, 4), xytext=(-34, 10), textcoords="offset points", color=ORANGE, fontsize=10)
ax.set_xlim(-5.2, 5.2); ax.set_ylim(-5.25, 5.2); ax.set_aspect("equal")
ax.set_xticks([-4, -2, 0, 2, 4]); ax.set_yticks([-4, -2, 0, 2, 4])
ax.tick_params(labelsize=9, length=0)
ax.grid(True, color=GRID, linewidth=.6, alpha=.55)
for s in ax.spines.values():
    s.set_color(GRID)
leg = ax.legend(loc="upper left", frameon=True, fontsize=11.5, handlelength=1.6,
                borderpad=.8, labelspacing=.7)
leg.get_frame().set_facecolor(CARD)
leg.get_frame().set_edgecolor(GRID)
leg.get_frame().set_alpha(.96)
plt.tight_layout(pad=.4)
fig.savefig("Presentations/fig_trajectory.png", transparent=True, bbox_inches="tight")
print("saved Presentations/fig_trajectory.png")
