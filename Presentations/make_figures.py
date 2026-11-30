"""Generate the charts used by the final presentation from the saved 50-seed results."""
import csv
import math
import os
import re
import statistics as st

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.lines import Line2D

NAVY = "#0A1628"
CARD = "#0E2038"
CYAN = "#22D3EE"
ORANGE = "#F59E0B"
WHITE = "#F8FAFC"
MUTED = "#94A3B8"
GRID = "#1E3A5F"
BOX = "#334155"
BOX_EDGE = "#64748B"
CORAL = "#FB7185"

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

METHODS = [("A*", "astar", CYAN), ("RRT", "rrt", ORANGE),
           ("PPO", "ppo", "#A78BFA"), ("SAC", "sac", CORAL),
           ("Hybrid", "hybr", "#34D399")]
DENS = ["medium", "extreme"]
DCOL = {"medium": CYAN, "extreme": ORANGE}


def load(algo, den):
    with open(f"results_{algo}_{den}.csv", newline="") as f:
        return list(csv.DictReader(f))


def summary(algo, den):
    rows = load(algo, den)
    ok = [r for r in rows if r["success"] == "1"]
    return dict(
        n=len(rows), succ=len(ok),
        collisions=sum(int(r["collisions"]) for r in rows),
        stuck=sum(int(r["stuck"]) for r in rows),
        ratio=st.mean(float(r["path_ratio"]) for r in ok) if ok else float("nan"),
        time=st.mean(float(r["time_s"]) for r in ok) if ok else float("nan"),
        tree=st.mean(int(r["tree_nodes"]) for r in rows) if "tree_nodes" in rows[0] else None,
        replans=sum(int(r["replans"]) for r in rows),
        nodes=sum(int(r["tree_nodes"]) for r in rows) if "tree_nodes" in rows[0] else None,
    )


S = {(a, d): summary(a, d) for _, a, _ in METHODS for d in DENS}
H = {d: {int(r["seed"]): r for r in load("hybr", d)} for d in DENS}
R = {d: {int(r["seed"]): r for r in load("rrt", d)} for d in DENS}


def save(fig, name):
    fig.savefig(f"Presentations/{name}", transparent=True, bbox_inches="tight", pad_inches=.05)
    plt.close(fig)
    print("saved", name)


# ------------------------------------------------------------------ success rate
def fig_success():
    fig, ax = plt.subplots(figsize=(10.2, 4.5), dpi=220)
    x = np.arange(len(METHODS))
    w = .36
    mv = [100 * S[(a, "medium")]["succ"] / 50 for _, a, _ in METHODS]
    ev = [100 * S[(a, "extreme")]["succ"] / 50 for _, a, _ in METHODS]
    b1 = ax.bar(x - w / 2, mv, w, color=CYAN, label="Medium (14 obstacles)", zorder=3)
    b2 = ax.bar(x + w / 2, ev, w, color=ORANGE, label="Extreme (36 obstacles)", zorder=3)
    for bars in (b1, b2):
        for b in bars:
            h = b.get_height()
            ax.text(b.get_x() + b.get_width() / 2, h + 2.2, f"{h:.0f}%",
                    ha="center", va="bottom", fontsize=10.5, color=WHITE)
    ax.set_xticks(x, [m[0] for m in METHODS], fontsize=12)
    ax.set_ylim(0, 108)
    ax.set_ylabel("Success rate (%)", fontsize=11)
    ax.yaxis.grid(True, color=GRID, linewidth=.8, alpha=.7, zorder=0)
    ax.set_axisbelow(True)
    for s in ["top", "right", "left"]:
        ax.spines[s].set_visible(False)
    ax.tick_params(length=0)
    leg = ax.legend(loc="upper center", bbox_to_anchor=(.5, 1.12), ncol=2, frameon=False, fontsize=11)
    fig.text(.99, -.02, "50 seeds per density", ha="right", color=MUTED, fontsize=9)
    save(fig, "fig_success.png")


# ------------------------------------------------------------------ path ratio dumbbell
def fig_path_ratio():
    fig, ax = plt.subplots(figsize=(10.8, 4.0), dpi=220)
    ys = np.arange(len(METHODS))[::-1]
    for y, (label, algo, color) in zip(ys, METHODS):
        m = S[(algo, "medium")]["ratio"]; e = S[(algo, "extreme")]["ratio"]
        ax.plot([m, e], [y, y], color="#475569", linewidth=2.4, zorder=2)
        ax.scatter([m], [y], s=150, color=CYAN, zorder=4, edgecolor=NAVY, linewidth=1.2)
        ax.scatter([e], [y], s=150, color=ORANGE, zorder=4, edgecolor=NAVY, linewidth=1.2)
        ax.text(m - .035, y + .15, f"{m:.2f}", ha="right", va="center", fontsize=10, color=CYAN)
        ax.text(e + .035, y - .15, f"{e:.2f}", ha="left", va="center", fontsize=10, color=ORANGE)
    ax.axvline(1.0, color=MUTED, linewidth=1.1, linestyle=(0, (4, 4)), zorder=1)
    ax.text(1.005, len(METHODS) - .35, "ideal = 1.0", color=MUTED, fontsize=9)
    ax.set_yticks(ys, [m[0] for m in METHODS], fontsize=12)
    ax.set_xlim(.92, 2.08)
    ax.set_xlabel("Flown distance / straight-line distance (successful episodes)", fontsize=10.5)
    ax.xaxis.grid(True, color=GRID, linewidth=.8, alpha=.7)
    ax.set_axisbelow(True)
    for s in ["top", "right", "left"]:
        ax.spines[s].set_visible(False)
    ax.tick_params(length=0)
    handles = [Line2D([0], [0], marker="o", color="none", markerfacecolor=CYAN, markersize=9, label="Medium"),
               Line2D([0], [0], marker="o", color="none", markerfacecolor=ORANGE, markersize=9, label="Extreme")]
    ax.legend(handles=handles, loc="upper right", bbox_to_anchor=(1.0, 1.17),
              frameon=False, fontsize=10.5, ncol=2)
    save(fig, "fig_path_ratio.png")


# ------------------------------------------------------------------ hybrid efficiency
def sign_test(k, n):
    kk = min(k, n - k)
    return min(1.0, 2 * sum(math.comb(n, i) for i in range(kk + 1)) / 2 ** n)


def fig_hybrid_efficiency():
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.6, 3.8), dpi=220,
                                   gridspec_kw={"width_ratios": [1, 1.25], "wspace": .28})
    # left: median paired nodes per plan
    ratios = []
    for d in DENS:
        rr = [int(H[d][s]["tree_nodes"]) / max(1, int(H[d][s]["replans"]))
              / (int(R[d][s]["tree_nodes"]) / max(1, int(R[d][s]["replans"]))) for s in H[d]]
        ratios.append(st.median(rr))
    bars = ax1.bar([0, 1], ratios, .5, color=[CYAN, ORANGE], zorder=3)
    for b, v in zip(bars, ratios):
        ax1.text(b.get_x() + b.get_width() / 2, v + .025, f"{v:.2f}x",
                 ha="center", fontsize=13, color=WHITE, fontweight="bold")
    ax1.axhline(1.0, color=MUTED, linewidth=1.2, linestyle=(0, (4, 4)))
    ax1.set_xticks([0, 1], ["Medium", "Extreme"], fontsize=11)
    ax1.set_ylim(0, 1.12); ax1.set_xlim(-.55, 1.55)
    ax1.set_ylabel("Hybrid nodes / RRT nodes", fontsize=10)
    ax1.set_title("Median nodes per plan", fontsize=12, color=WHITE, pad=10)
    ax1.yaxis.grid(True, color=GRID, linewidth=.8, alpha=.7); ax1.set_axisbelow(True)
    for s in ["top", "right", "left"]:
        ax1.spines[s].set_visible(False)
    ax1.tick_params(length=0)
    ax1.text(.02, 1.02, "1.0 = same as RRT", transform=ax1.transAxes, fontsize=8.5, color=MUTED)

    # right: paired extreme route lengths on common successes
    both = [s for s in H["extreme"] if H["extreme"][s]["success"] == "1" and R["extreme"][s]["success"] == "1"]
    rv = [float(R["extreme"][s]["path_ratio"]) for s in both]
    hv = [float(H["extreme"][s]["path_ratio"]) for s in both]
    for a, b in zip(rv, hv):
        ax2.plot([0, 1], [a, b], color="#475569", linewidth=1.0, alpha=.45, zorder=2)
    ax2.plot([0, 1], [st.mean(rv), st.mean(hv)], color=CYAN, linewidth=3.2, zorder=4,
             marker="o", markersize=8, markeredgecolor=NAVY)
    ax2.text(0, st.mean(rv) + .10, f"{st.mean(rv):.2f}", ha="center", color=ORANGE, fontsize=12, fontweight="bold")
    ax2.text(1, st.mean(hv) - .13, f"{st.mean(hv):.2f}", ha="center", color=CYAN, fontsize=12, fontweight="bold")
    shorter = sum(b < a for a, b in zip(rv, hv))
    ax2.set_xticks([0, 1], ["RRT", "Hybrid"], fontsize=12)
    ax2.set_xlim(-.18, 1.18); ax2.set_ylim(.85, 2.35)
    ax2.set_ylabel("Path ratio", fontsize=10)
    ax2.set_title("Extreme: seeds solved by both (n = 17)", fontsize=12, color=WHITE, pad=10)
    ax2.yaxis.grid(True, color=GRID, linewidth=.8, alpha=.7); ax2.set_axisbelow(True)
    for s in ["top", "right", "left"]:
        ax2.spines[s].set_visible(False)
    ax2.tick_params(length=0)
    ax2.text(.55, .93, f"{shorter}/{len(both)} shorter\nsign test p = {sign_test(shorter, len(both)):.3f}",
             transform=ax2.transAxes, ha="center", fontsize=9.5, color=WHITE,
             bbox=dict(boxstyle="round,pad=.45", facecolor=CARD, edgecolor=GRID))
    save(fig, "fig_hybrid_efficiency.png")
    print("hybrid ratios", ratios, "shorter", shorter, "/", len(both))


# ------------------------------------------------------------------ training curves
def parse_log(fn):
    text = open(fn, encoding="utf-16", errors="ignore").read().splitlines()
    out, last = [], None
    for ln in text:
        m = re.search(r"success_rate\s*\|\s*([0-9.]+)", ln)
        if m:
            last = float(m.group(1))
        m = re.search(r"total_timesteps\s*\|\s*([0-9]+)", ln)
        if m and last is not None:
            out.append((int(m.group(1)), last))
            last = None
    return np.array(out, float)


def smooth(y, k):
    if len(y) < k:
        return y
    pad = np.pad(y, (k // 2, k - 1 - k // 2), mode="edge")
    return np.convolve(pad, np.ones(k) / k, mode="valid")


def fig_training():
    p = parse_log("ppo_train.log")
    s = parse_log("sac_train.log")
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.6, 3.8), dpi=220,
                                   gridspec_kw={"wspace": .26})
    for ax, d, color, title, win in [(ax1, p, CYAN, "PPO — 2.0M steps", 5),
                                     (ax2, s, ORANGE, "SAC — 600k steps", 15)]:
        ax.plot(d[:, 0] / 1000, d[:, 1], color=color, alpha=.25, linewidth=1)
        ax.plot(d[:, 0] / 1000, smooth(d[:, 1], win), color=color, linewidth=2.8)
        ax.set_ylim(0, .82)
        ax.set_xlabel("Training steps (thousands)", fontsize=10)
        ax.set_title(title, fontsize=13, color=WHITE, pad=10)
        ax.yaxis.grid(True, color=GRID, linewidth=.8, alpha=.7)
        ax.set_axisbelow(True)
        for sp in ["top", "right"]:
            ax.spines[sp].set_visible(False)
        ax.tick_params(length=0)
    ax1.set_ylabel("Training success rate", fontsize=10)
    ax1.annotate(f"{p[-1,1]:.2f}", (p[-1, 0] / 1000, p[-1, 1]), xytext=(-40, 12),
                 textcoords="offset points", color=CYAN, fontsize=11, fontweight="bold",
                 arrowprops=dict(arrowstyle="-", color=CYAN, lw=1))
    peak_i = int(np.argmax(s[:, 1]))
    ax2.scatter([s[peak_i, 0] / 1000], [s[peak_i, 1]], s=45, color=WHITE, zorder=5)
    ax2.annotate(f"peak {s[peak_i,1]:.2f}\n@ {s[peak_i,0]/1000:.0f}k",
                 (s[peak_i, 0] / 1000, s[peak_i, 1]), xytext=(18, 16), textcoords="offset points",
                 color=WHITE, fontsize=9.5,
                 arrowprops=dict(arrowstyle="-", color=WHITE, lw=1, alpha=.7))
    ax2.axvline(100, color=CYAN, linewidth=1.4, linestyle=(0, (4, 4)))
    ax2.text(104, .05, "shipped\n100k checkpoint", color=CYAN, fontsize=9)
    ax2.scatter([s[-1, 0] / 1000], [s[-1, 1]], s=45, color=CORAL, zorder=5)
    ax2.text(.98, .93, f"600k endpoint {s[-1,1]:.2f}", transform=ax2.transAxes,
             ha="right", va="top", color=CORAL, fontsize=9.5)
    save(fig, "fig_training.png")


# ------------------------------------------------------------------ layouts
def boxes_for(density, seed, n_boxes):
    ARENA = 5.0
    rng = np.random.default_rng(seed)
    boxes = []
    while len(boxes) < n_boxes:
        c = rng.uniform(-ARENA + .5, ARENA - .5, 2)
        half = rng.uniform(.2, .5, 2)
        if np.linalg.norm(c - np.array([-4, -4])) < 1.5 or np.linalg.norm(c - np.array([4, 4])) < 1.5:
            continue
        boxes.append((c[0], c[1], half[0], half[1]))
    return boxes


def fig_layouts():
    fig, axes = plt.subplots(1, 2, figsize=(10.6, 4.6), dpi=220, gridspec_kw={"wspace": .08})
    for ax, (den, n) in zip(axes, [("medium", 14), ("extreme", 36)]):
        for (cx, cy, hx, hy) in boxes_for(den, 0, n):
            ax.add_patch(Rectangle((cx - hx, cy - hy), 2 * hx, 2 * hy,
                                   facecolor=BOX, edgecolor=BOX_EDGE, linewidth=.7))
        ax.scatter([-4], [-4], s=110, color=CYAN, edgecolor=NAVY, zorder=5)
        ax.scatter([4], [4], s=140, facecolor="none", edgecolor=ORANGE, linewidth=2.2, zorder=5)
        ax.set_xlim(-5.15, 5.15); ax.set_ylim(-5.15, 5.15); ax.set_aspect("equal")
        ax.set_xticks([-4, 0, 4]); ax.set_yticks([-4, 0, 4])
        ax.tick_params(labelsize=8.5, length=0)
        ax.grid(True, color=GRID, linewidth=.5, alpha=.5)
        for sp in ax.spines.values():
            sp.set_color(GRID)
        ax.set_title(f"{den.capitalize()} — {n} obstacles", fontsize=12.5, color=WHITE, pad=8)
    axes[0].text(-4, -4.45, "start", color=CYAN, fontsize=9, ha="center")
    axes[1].text(4, 4.42, "goal", color=ORANGE, fontsize=9, ha="center")
    fig.text(.5, -.02, "Seed 0 layouts, top-down view of the 10 x 10 m arena", ha="center", color=MUTED, fontsize=9)
    save(fig, "fig_layouts.png")


if __name__ == "__main__":
    fig_success()
    fig_path_ratio()
    fig_hybrid_efficiency()
    fig_training()
    fig_layouts()
    for d in DENS:
        print(d, {a: (S[(a, d)]["succ"], round(S[(a, d)]["ratio"], 2)) for _, a, _ in METHODS})
