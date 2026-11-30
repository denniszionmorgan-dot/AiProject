# Drone navigation: five methods on one benchmark

All five methods fly the same simulated Crazyflie (PyBullet + DSLPID, fixed 0.5 m altitude) through the
same 10 x 10 m arena from `(-4, -4)` to `(4, 4)`. Each method is a standalone script and can be run on its
own. Obstacles are axis-aligned boxes; the planners build a 0.25 m occupancy grid online from a simulated
24-ray, 3 m range sensor. The RL methods have no map and no planner: they map the same range readings plus
goal vector, velocity and previous action (stacked over four time offsets) directly to a 2D position offset.

## Evaluation protocol

- Seeds `0..19`, one episode per seed, 90 s simulated time per episode.
- Success: within 0.30 m of the goal. Contact with an obstacle, a flip, falling below 0.15 m, leaving the
  arena, or a 3 s stall all end the episode as a failure. `MAX_STUCK = 0`.
- Benchmark wind is zero (wind was used only during RL training for robustness).
- Every method uses the same simulator, PID controller, sensor, geofence and failure checks.

## What changed in each method

**A\* (`drone_astar.py`)** - Unknown cells carry a small extra cost (0.35) so A* prefers corridors it has
actually sensed; free cells near known obstacles get a soft clearance cost instead of only hard inflation.
Path validation samples whole segments rather than relying on cell endpoints, which stops corner cutting.
Replanning uses the stuck history as a penalty map, and the follower slows down near clutter and clamps
every target to the geofence. Success: medium 90% -> 100%, extreme 15% -> 50%.

**RRT (`drone_rrt.py`)** - Goal-biased RRT (15%) with three inflation levels, nearest-node attachment,
random shortcutting (80 iterations) and a two-cell arena boundary margin. The follower uses the same
adaptive reach and final-goal carrot as A*. Extreme success 45% -> 60% and path ratio 2.10.

**PPO (`drone_ppo.py`)** - Retrained for 2.0M steps with a longer horizon (`gamma` 0.9985), 50 s training
episodes (the old limit was 25 s), and a curriculum that ramps from sparse/medium to dense/extreme. Reward
shaping adds clearance and action-smoothness penalties to the original progress/time/crash/success terms;
`VecNormalize` reward statistics are saved next to the policy. Training success rose from ~0.32 to 0.67.
Evaluation: medium improved to 95%, but extreme remains weak at 20% (the old policy scored 30% there),
which is why the hybrid uses PPO only as a sampling prior.

**SAC (`drone_sac.py`)** - Retrained with the same longer episodes, curriculum and reward shaping, plus
randomized wind during training (`gamma` 0.999, 2 parallel environments). Training was unstable: mixed-
curriculum success peaked around 120k steps (0.40) and fell to about 0.13 by 500k. The best saved
checkpoint (100k) is therefore used as the SAC result; the finished 600k policy is kept separately for
transparency. The v1 policy is preserved as `sac_drone_v1.zip`.

**Hybrid (`drone_hybr.py`)** - PPO proposes 35% of the RRT samples: it is asked for a direction from a
promising tree node (usually the frontier node closest to the goal) and proposes a target along that
direction with lateral noise. Goal-biased and uniform samples make up the rest. Every tree edge and every
shortcut is still validated on the inflated grid, nodes use RRT* cheapest-parent selection, and the
validated RRT path is the only flight authority. If no validated path exists the drone hovers and
resamples; it never executes an unvalidated learned action. With `--no-ppo`, or if the model file is
missing, the script degrades to plain RRT. `tree_nodes` and `ppo_samples` are recorded per episode.

## Results (20 seeds, 90 s, wind 0)

| Density | Method | Success | Collisions | Stuck | Path ratio* | Time* | Tree nodes** |
|---|---|---:|---:|---:|---:|---:|---:|
| medium | A* | 20/20 (100%) | 0 | 0 | 1.08 | 9.2 s | - |
| medium | RRT | 17/20 (85%) | 3 | 0 | 1.46 | 12.8 s | 1204 |
| medium | PPO | 19/20 (95%) | 1 | 0 | 1.19 | 9.8 s | - |
| medium | SAC (v2, 100k ckpt) | 18/20 (90%) | 2 | 0 | 1.38 | 13.6 s | - |
| medium | PPO+RRT hybrid | 20/20 (100%) | 0 | 0 | 1.50 | 13.9 s | 1386 |
| extreme | A* | 10/20 (50%) | 10 | 0 | 1.58 | 18.1 s | - |
| extreme | RRT | 12/20 (60%) | 8 | 0 | 2.10 | 27.8 s | 3757 |
| extreme | PPO | 4/20 (20%) | 16 | 0 | 1.17 | 9.3 s | - |
| extreme | SAC (v2, 100k ckpt) | 4/20 (20%) | 13 | 1 | 1.57 | 15.7 s | - |
| extreme | PPO+RRT hybrid | 9/20 (45%) | 10 | 1 | 1.35 | 15.2 s | 3287 |

\* Mean over successful episodes; path ratio is flown distance divided by the 11.31 m straight-line
distance. \** Mean total nodes generated per episode (all replans); not reported for grid or reactive methods.

## Reading the hybrid results

On medium clutter the hybrid never failed (20/20) while RRT failed 3 seeds; path ratio is essentially the
same as RRT (1.50 vs 1.46). Per planning call the PPO-guided tree needed fewer nodes than RRT: the median
paired nodes-per-replan ratio is 0.68 in medium and 0.81 in extreme (hybrid lower on 16/20 and 15/20 seeds
respectively). Total per-episode node counts are less clean because the hybrid sometimes replans more
often, which is why the table reports both the per-plan ratio here and total nodes above.

In extreme clutter the hybrid succeeds on 9/20 seeds versus RRT's 12/20, but its successful routes are much
shorter (ratio 1.35 vs 2.10). The 95% Wilson intervals overlap heavily (hybrid 26-66%, RRT 39-78%), so the
success difference is not statistically decisive at 20 seeds; the consistent signal is the shorter path.
The failure mode is the partially known map: the sparse 24-ray sensor misses narrow boxes at long range,
so a learned shortcut can point through a gap that later turns out to be blocked. Many safety gates were
tested (clearance-inflated proposals, mapped-space-only proposals, first-plan pure RRT, braking on sharp
replans, RRT fallback below two-cell clearance); each either had no effect or changed the route sequence
enough to lose more episodes than it saved, so the final version keeps the simple validated-RRT design.

## SAC and the training instability

SAC reached 90% on medium (ratio 1.38) but only 20% on extreme, with 13 of its 16 failures caused by
contact. That is the same extreme success as the preserved v1 policy (20%), though v1's successful routes
were shorter (ratio 1.06 vs 1.57). The difference between the two RL methods is that PPO's medium routes
are shorter (1.19 vs 1.38) and it crashes less often there (1 vs 2 collisions).

The number reported for SAC is the 100k-step checkpoint, not the 600k endpoint. Mixed-curriculum success
peaked near 120k steps (0.40) and then declined to about 0.13 by 500k. Ten-seed previews of the saved
checkpoints show the same pattern: 150k solves 5/10 medium and 0/10 extreme, and 200-300k solve at most
5/10 medium and 0/10 extreme, while 100k solves 9/10 medium and 2/10 extreme. The endpoint is kept as
`sac_drone_v2_final.zip` so the instability is reproducible rather than hidden. This is a training-budget
and stability limitation of SAC on this reward, not a benchmark change.

## Limitations

- 20 seeds per density: extreme success differences of a few episodes are within sampling noise.
- 2D, fixed altitude, static obstacles, no actuator noise beyond the simulated physics; wind is not used in
  the final benchmark.
- The grid treats unsensed cells as free. Both RRT and the hybrid can therefore plan through an unmapped
  gap; the PID can also cut a corner that was valid on the grid.
- Reactive RL policies are strong in medium clutter but generalize poorly to extreme clutter (PPO 20%);
  the hybrid uses PPO only as a sampling prior for that reason.
- The hybrid's benefit is fewer nodes per plan and shorter successful routes, not a higher extreme success
  rate than RRT.

## Reproduction

```powershell
# planners
python drone_astar.py --density medium --episodes 20
python drone_rrt.py   --density extreme --episodes 20

# RL evaluation (models already trained)
python drone_ppo.py eval --density medium --episodes 20
python drone_sac.py eval --density extreme --episodes 20

# hybrid, with a PPO-ablation option
python drone_hybr.py --density medium --episodes 20
python drone_hybr.py --density extreme --episodes 20 --no-ppo

# retraining (optional)
python drone_ppo.py train --steps 2000000 --envs 4
python drone_sac.py train --steps 600000 --envs 2 --wind 0.02
```

Result CSVs are written as `results_<method>_<density>.csv`; training logs are `ppo_train.log` and
`sac_train.log`. `sac_drone.zip` is the early-stopped 100k SAC checkpoint used in the table; the finished
600k endpoint is `sac_drone_v2_final.zip`.
