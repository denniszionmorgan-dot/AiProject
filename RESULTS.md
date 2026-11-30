# Drone navigation: five methods on one benchmark

All five methods fly the same simulated Crazyflie (PyBullet + DSLPID, fixed 0.5 m altitude) through the
same 10 x 10 m arena from `(-4, -4)` to `(4, 4)`. Each method is a standalone script and can be run on its
own. Obstacles are axis-aligned boxes; the planners build a 0.25 m occupancy grid online from a simulated
24-ray, 3 m range sensor. The RL methods have no map and no planner: they map the same range readings plus
goal vector, velocity and previous action (stacked over four time offsets) directly to a 2D position offset.

## Evaluation protocol

- Seeds `0..49`, one episode per seed, 90 s simulated time per episode.
- Success: within 0.30 m of the goal. Contact with an obstacle, a flip, falling below 0.15 m, leaving the
  arena, or a 3 s stall all end the episode as a failure. `MAX_STUCK = 0`.
- Benchmark wind is zero (wind was used only during RL training for robustness).
- Every method uses the same simulator, PID controller, sensor, geofence and failure checks.

## What changed in each method

**A\* (`drone_astar.py`)** - Unknown cells carry a small extra cost (0.35) so A* prefers corridors it has
actually sensed; free cells near known obstacles get a soft clearance cost instead of only hard inflation.
Path validation samples whole segments rather than relying on cell endpoints, which stops corner cutting.
Replanning uses the stuck history as a penalty map, and the follower slows down near clutter and clamps
every target to the geofence. On the 50-seed benchmark it reaches 49/50 on medium and 27/50 on extreme.

**RRT (`drone_rrt.py`)** - Goal-biased RRT (15%) with three inflation levels, nearest-node attachment,
random shortcutting (80 iterations) and a two-cell arena boundary margin. The follower uses the same
adaptive reach and final-goal carrot as A*. On the 50-seed benchmark: 42/50 medium, 26/50 extreme,
extreme path ratio 1.82.

**PPO (`drone_ppo.py`)** - Retrained for 2.0M steps with a longer horizon (`gamma` 0.9985), 50 s training
episodes (the old limit was 25 s), and a curriculum that ramps from sparse/medium to dense/extreme. Reward
shaping adds clearance and action-smoothness penalties to the original progress/time/crash/success terms;
`VecNormalize` reward statistics are saved next to the policy. Training success rose from ~0.32 to 0.67.
On the 50-seed benchmark: medium 49/50 (98%), extreme 15/50 (30%). Extreme is still the weak point,
which is why the hybrid uses PPO only as a sampling prior.

**SAC (`drone_sac.py`)** - Retrained with the same longer episodes, curriculum and reward shaping, plus
randomized wind during training (`gamma` 0.999, 2 parallel environments). Training was unstable: mixed-
curriculum success peaked around 120k steps (0.40), fell to about 0.13 by 500k, and ended at 0.11 at 600k. The best saved
checkpoint (100k) is therefore used as the SAC result; the finished 600k policy is kept separately for
transparency. The v1 policy is preserved as `sac_drone_v1.zip`.

**Hybrid (`drone_hybr.py`)** - PPO proposes 35% of the RRT samples: it is asked for a direction from a
promising tree node (usually the frontier node closest to the goal) and proposes a target along that
direction with lateral noise. Goal-biased and uniform samples make up the rest. Every tree edge and every
shortcut is still validated on the inflated grid, nodes use RRT* cheapest-parent selection, and the
validated RRT path is the only flight authority. If no validated path exists the drone hovers and
resamples; it never executes an unvalidated learned action. With `--no-ppo`, or if the model file is
missing, the script degrades to plain RRT. `tree_nodes` and `ppo_samples` are recorded per episode.

## Results (50 seeds, 90 s, wind 0)

| Density | Method | Success | Collisions | Stuck | Path ratio* | Time* | Tree nodes** |
|---|---|---:|---:|---:|---:|---:|---:|
| medium | A* | 49/50 (98%) | 1 | 0 | 1.09 | 9.4 s | - |
| medium | RRT | 42/50 (84%) | 7 | 1 | 1.34 | 11.3 s | 923 |
| medium | PPO | 49/50 (98%) | 1 | 0 | 1.16 | 9.3 s | - |
| medium | SAC (v2, 100k ckpt) | 41/50 (82%) | 8 | 0 | 1.34 | 13.3 s | - |
| medium | PPO+RRT hybrid | 47/50 (94%) | 2 | 1 | 1.36 | 12.0 s | 1077 |
| extreme | A* | 27/50 (54%) | 21 | 2 | 1.46 | 16.4 s | - |
| extreme | RRT | 26/50 (52%) | 24 | 0 | 1.82 | 22.4 s | 2958 |
| extreme | PPO | 15/50 (30%) | 34 | 1 | 1.20 | 9.7 s | - |
| extreme | SAC (v2, 100k ckpt) | 9/50 (18%) | 33 | 5 | 1.54 | 15.4 s | - |
| extreme | PPO+RRT hybrid | 23/50 (46%) | 26 | 1 | 1.51 | 16.7 s | 3110 |

\* Mean over successful episodes; path ratio is flown distance divided by the 11.31 m straight-line
distance. \** Mean total nodes generated per episode (all replans); not reported for grid or reactive methods.

## Reading the hybrid results

On medium clutter the hybrid succeeded on 47/50 seeds, within sampling noise of A* (49/50) and PPO
(49/50) but below both point estimates, and above RRT (42/50). Its successful routes are
about as long as RRT's: on the 41 seeds both solve, the paired mean ratio is 1.35 for the hybrid and 1.34
for RRT. Across individual planning calls the PPO-guided tree is cheaper: the median paired nodes-per-replan
ratio is 0.73 in medium and 0.91 in extreme (hybrid lower on 44/50 and 33/50 seeds), and aggregated over all
plans it uses 0.97x RRT's nodes in medium and 0.99x in extreme. Total per-episode node counts are slightly
higher (1077 vs 923 medium, 3110 vs 2958 extreme) because the hybrid replans more often (417 vs 346 and 797
vs 750 total replans) and because failed episodes can generate very large trees. The per-plan comparison is
the fair measure of the sampling prior; the per-episode total is what the run actually paid.

In extreme clutter the hybrid succeeds on 23/50 seeds versus RRT's 26/50, but its successful routes are
noticeably shorter: on the 17 seeds both solve, the paired mean ratio is 1.36 versus 1.59, with the hybrid
shorter on 14 of 17 (two-sided sign test p = 0.013). The 95% Wilson intervals overlap (hybrid 33-60%, RRT
39-65%), so the success difference is not statistically decisive at 50 seeds; the consistent signal is the
shorter path. The failure mode is the partially known map: the sparse 24-ray sensor misses narrow boxes at
long range, so a learned shortcut can point through a gap that later turns out to be blocked. Many safety
gates were tested (clearance-inflated proposals, mapped-space-only proposals, first-plan pure RRT, braking on
sharp replans, RRT fallback below two-cell clearance); each either had no effect or changed the route
sequence enough to lose more episodes than it saved, so the final version keeps the simple validated-RRT
design.

## SAC and the training instability

On the 50-seed benchmark SAC reaches 41/50 on medium (ratio 1.34) and 9/50 on extreme (ratio 1.54),
with 33 of its 41 failures caused by contact and 5 by stalling. The same checkpoint scored 18/20 medium
and 4/20 extreme on the earlier 20-seed run, so its medium rate drops from 90% to 82% when the sample
grows, while the extreme rate is unchanged. Against PPO on the same 50 seeds, SAC's medium routes are
longer (1.34 vs 1.16), it crashes more (8 vs 1 collisions) and it is slower (13.3 s vs 9.3 s); on extreme
both RL policies are clearly below the planners.

The number reported for SAC is the 100k-step checkpoint, not the 600k endpoint. Mixed-curriculum success
peaked near 120k steps (0.40), declined to about 0.13 by 500k, and ended at 0.11 at 600k. Ten-seed previews of the saved
checkpoints show the same pattern: 150k solves 5/10 medium and 0/10 extreme, and 200-300k solve at most
5/10 medium and 0/10 extreme, while 100k solves 9/10 medium and 2/10 extreme. The endpoint is kept as
`sac_drone_v2_final.zip` so the instability is reproducible rather than hidden. This is a training-budget
and stability limitation of SAC on this reward, not a benchmark change.

## Limitations

- 50 seeds per density: extreme success differences of a few episodes are still within sampling noise.
- 2D, fixed altitude, static obstacles, no actuator noise beyond the simulated physics; wind is not used in
  the final benchmark.
- The grid treats unsensed cells as free. Both RRT and the hybrid can therefore plan through an unmapped
  gap; the PID can also cut a corner that was valid on the grid.
- Reactive RL policies are strong in medium clutter but generalize poorly to extreme clutter (PPO 30%,
  SAC 18%); the hybrid uses PPO only as a sampling prior for that reason.
- The hybrid's benefit is a smaller tree per plan and shorter successful extreme routes, not a higher
  success rate than A* or RRT.

## Reproduction

```powershell
# planners
python drone_astar.py --density medium  --episodes 50 --wind 0
python drone_astar.py --density extreme --episodes 50 --wind 0
python drone_rrt.py   --density medium  --episodes 50 --wind 0
python drone_rrt.py   --density extreme --episodes 50 --wind 0

# RL evaluation (models already trained)
python drone_ppo.py eval --density medium  --episodes 50 --wind 0
python drone_ppo.py eval --density extreme --episodes 50 --wind 0
python drone_sac.py eval --density medium  --episodes 50 --wind 0
python drone_sac.py eval --density extreme --episodes 50 --wind 0

# hybrid, with a PPO-ablation option
python drone_hybr.py --density medium  --episodes 50 --wind 0
python drone_hybr.py --density extreme --episodes 50 --wind 0
python drone_hybr.py --density extreme --episodes 50 --wind 0 --no-ppo

# retraining (optional)
python drone_ppo.py train --steps 2000000 --envs 4
python drone_sac.py train --steps 600000 --envs 2 --wind 0.02
```

Result CSVs are written as `results_<method>_<density>.csv`; training logs are `ppo_train.log` and
`sac_train.log`. `sac_drone.zip` is the early-stopped 100k SAC checkpoint used in the table; the finished
600k endpoint is `sac_drone_v2_final.zip`. The earlier 20-seed benchmark is archived in `results_20seed/`
and `RESULTS_20seed.md`.
