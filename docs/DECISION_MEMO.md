# Decision memo: planning for a warehouse robot fleet

*Plain words first, numbers second. Every number comes from a run you can repeat (see the last section).*

## 1. The answer in one minute

**What was asked.** A fleet of 10 to 1,000 warehouse robots needs safe moves every step. Which planner should run it, how should it react when things go wrong, and what hurts it most?

**What I recommend.**
- **Use PIBT as the default planner**, with one small add-on (treat long-stalled robots as obstacles). It scaled to 1,000 robots with no collisions or deadlocks in any calm run, using about 15 ms per step in plain Python.
- **Use tuned prioritized planning only for small or medium fleets** (up to about 250 robots, up to about 20% of floor cells occupied) **when you can afford tens of milliseconds per step.** There it completes 8% to 15% more tasks than PIBT. Past about 40% density, or beyond about 500 robots, it collides and its compute cost explodes.
- **Replanning (Problem 2):** for prioritized planning, replan *everyone together*. The cheaper "only replan whoever's path broke" design is faster but unsafe in our tests. PIBT needs no replan rule; it recomputes every robot's next move each step, cheaply.
- **Disturbances (Problem 3), worst to mildest:** robots that break down permanently (they become obstacles in aisles), then demand concentrated on a few stations (hot spots), then random delays, then closed cells. A simple fix for PIBT (go around broken robots) raised the throughput kept under heavy breakdowns from 15% to 56% on fresh seeds.

**The decision sentence.** *I chose PIBT over tuned prioritized planning because at 40% to 50% density it completed 12% to 31% more tasks than prioritized planning, in about 1 to 1.6 ms per step instead of 270 to 650 ms, and never failed, while prioritized failed every run. It breaks when robots stop permanently in aisles, unless it treats them as obstacles. Prioritized planning wins by 8% to 15% in the middle range (5% to 20% density), at 20 to 100 times the compute.*

## 2. What was tested, in plain words

- **The world:** a grid. Shelves are walls. Robots move one cell (or wait) per step, all at once. A *referee* (collision checker) cancels any move that would collide or break the rules, and counts it.
- **The workload:** every robot always has one random goal. When it arrives, one task counts and a new random goal appears. Each robot's goal list comes from its own seeded random stream, so every planner sees exactly the same errands.
- **The score:** *throughput* = tasks completed per step after a warm-up. A run **fails** if there is any collision or illegal move, a deadlock (nothing moves for 50 steps), a planner timeout, or no task finished for 200 steps. This is strict on purpose.
- **The planners:**
  - *Prioritized planning:* robots are ranked. Each plans a route in space and time that avoids cells reserved by higher-ranked robots.
  - *PIBT:* no routes. Each step, every robot picks only its next cell. If another robot is in the way, it asks it to move (inheriting the asker's priority). If that fails, the asker tries its next-best cell.
  - Both were tuned on seeds 0 to 9 and judged on seeds 100 and up, which were never used for tuning.
- **Maps:** a 33x21 warehouse (273 free cells; up to 136 robots), a 65x41 one (985 free cells; 100 robots, for disturbances), and a 129x81 one (3,729 free cells; up to 1,000 robots).

## 3. Problem 1: scale

![Density comparison](figures/01_density_comparison.png)

*33x21 warehouse, 20 held-out seeds. Orange = prioritized planning, blue = PIBT, dashed = default settings, solid = tuned.*

| Density (robots) | PIBT tuned | Prioritized tuned | Difference (95% interval, 20 seeds) | Prioritized runs failed |
|---|---|---|---|---|
| 5% (14) | 0.60 | 0.65 | +8% (+0.04 to +0.06 tasks/step) | 0% |
| 10% (27) | 0.94 | 1.08 | +15% | 0% |
| 20% (55) | 1.35 | 1.55 | +16% | 0% |
| 30% (82) | 1.49 | 1.55 | +4% (barely above noise) | 10% |
| 40% (109) | 1.53 | 1.37 | -10% | 100% |
| 50% (136) | 1.45 | 1.11 | -24% | 100% |

Prioritized planning won in 20 of 20 seeds at 5% to 20% density. PIBT won in 20 of 20 seeds at 40% and 50%. PIBT never failed in any run in this table (0 of 160). Compute per step at 50% density: PIBT 1.6 ms, prioritized 650 ms. The *untuned* prioritized planner was much worse (0.04 to 0.3 tasks/step, failing from 10% density up), which is why tuning mattered.

![Scaling to 1,000 robots](figures/02_scaling_to_1000_robots.png)

*129x81 warehouse, 3 seeds, 120 measured steps. Prioritized planning was given a 1 second budget per step, as a real-time system would allow.*

| Robots | PIBT throughput | PIBT ms/step (mean, max) | Prioritized throughput | Prioritized ms/step | Prioritized runs failed |
|---|---|---|---|---|---|
| 100 | 1.21 | 3.0, 14 | 1.31 | 9 | 0% |
| 250 | 2.63 | 7.5, 28 | 3.10 | 55 | 0% |
| 500 | 3.99 | 11.6, 41 | 4.75 | 372 (hits budget) | 67% |
| 750 | 4.46 | 15.4, 40 | 0.17 | 947 | 100% |
| 1,000 | 4.01 | 14.8, 34 | 0.02 | 1,005 | 100% |

- **PIBT handles 1,000 robots** with zero failures, and throughput levels off around 750 to 1,000 robots (the floor is getting crowded at about 20% to 27% density).
- **Prioritized planning's compute grows roughly with the square of the fleet.** Without any budget its mean time was 8 ms at 100 robots, 34 ms at 250 and 310 ms at 500 (max 876 ms). Under a 1 second budget it falls apart past about 500 robots because most robots are left waiting.

## 4. Problem 2: replanning

**Question:** how can we reduce replanning, and what should be replanned when something fails?

- **PIBT has no replanning problem.** It recomputes every robot's next move every step; this costs about 0.6 to 0.9 ms per step for 100 robots (about 23 ms when cells are closing, because every closed cell forces the distance maps to be recomputed).
- **Prioritized planning has two designs.**
  - *Incremental:* only a robot whose own path ran out replans; others keep their committed paths. About 8 single-robot searches per step instead of about 100 (12 times fewer).
  - *Everyone together:* whenever anyone needs a plan, all robots replan in priority order. About 100 searches per step.
- **Result:** the incremental design is **unsafe** in our implementation. Even in a calm world it failed every run and kept only 22% of throughput (0.49 vs 2.24 tasks/step), because committed old paths can box a robot in with no legal move, and one failure cascades. Replanning everyone together had zero failures.

![Replan rules](figures/04_replan_rules_incremental.png)

- **Which rule?** Under disturbances, "replan everyone when anything happens" restored most of the throughput (for example 1.93 vs 0.44 to 0.54 tasks/step under 5% delays) while "replan only the affected robots" and "wait locally" did not. Periodic full replanning (every 10 steps) recovered throughput in calm conditions at a sixth of the replanning (17.7 vs 102 searches per step) but still collided.
- **Answer:** *replan everyone, together.* With that design the rule stops mattering (all four behave the same), and the saving has to come from elsewhere (a shorter time budget, or using PIBT).

## 5. Problem 3: disturbances

![Disturbance damage](figures/03_disturbance_damage.png)

*65x41 warehouse, 100 robots (10% density), 5 seeds. Top row: share of calm-world throughput kept. Bottom row: share of runs that failed. Intensities differ per disturbance, so compare the shapes and the worst cases, not the x-axis numbers.*

| Disturbance (intensity) | PIBT keeps | Prioritized keeps | Failures |
|---|---|---|---|
| Permanent breakdowns (0.0005 per robot per step, about 15 robots by the end) | 51% | 71% | none |
| Permanent breakdowns (0.002, capped at 20% of the fleet) | 13% | 36% | PIBT deadlocks in 4 of 5 |
| Hot spots (half of goals sent to 6 stations) | 73% | 66% | prioritized collides in 2 of 5 |
| Hot spots (90% of goals) | 48% | 27% | prioritized collides in 5 of 5 |
| Delays (20% chance a robot fails to move each step) | 71% | 61% | prioritized collides in 4 of 5 |
| Closed cells (up to 20 cells at a time, each for 60 steps) | 83% to 98% | 83% to 97% | none |

**What disturbs a planner most:**
1. **Permanent breakdowns.** A stopped robot is a wall in a 1-cell-wide aisle. A planner that ignores it keeps queueing behind it.
2. **Hot spots.** Concentrated demand creates a permanent traffic jam near the stations.
3. **Delays.** Costly, but the loss grows steadily rather than collapsing.
4. **Closed cells.** Mild here, because the warehouse has many alternative aisles.

**Optimising against the worst one.** The cause, confirmed with a small test: plain PIBT picks the neighbour closest to the goal, and "stay put" always looks closer than any detour, so robots wait behind a broken robot forever. The fix (`stall_memory`): a robot that has been unable to move for 5 steps in a row is treated as an obstacle in the distance maps.

![Breakdown mitigation](figures/05_breakdown_mitigation.png)

| Fresh seeds 200 to 209 | Plain PIBT keeps | With the fix | Fix wins in |
|---|---|---|---|
| 0.0005 breakdowns | 40% | 79% | 10 of 10 seeds |
| 0.001 | 27% | 64% | 10 of 10 |
| 0.002 | 15% | 56% | 10 of 10 (plain failed 8 of 10 runs; the fix 0 of 10) |

It did no harm in calm conditions, under delays, or with closed cells (same throughput). Prioritized planning already routes around stopped robots, which is why it kept more than plain PIBT here.

## 6. Limits of this study

- **One kind of map.** The warehouses are regular shelf blocks with many loops. PIBT's known weakness (dead ends, no loops) never appeared here; a test shows it does get stuck in a dead-end corridor. A map with dead ends could change the answer.
- **Uniform random goals** (plus the hot-spot variant). Real orders are not uniform.
- **Python timings on one laptop,** with runs in parallel. They show the *growth* (PIBT's time per step grew more slowly than the fleet; prioritized planning's grew roughly with its square), not production numbers. A C++ implementation would be 10 to 100 times faster for both.
- **The prioritized planner is my implementation.** A better one might beat these numbers. The result is "this implementation, tuned this way".
- **Short runs.** 300 steps (150 for the 1,000-robot test). On the big map a trip takes about 60 steps, so per-robot counts such as "starved robots" are not meaningful there. Throughput comparisons are.
- **Only 3 to 5 seeds** for the scale and disturbance studies. The density study used 20 and the breakdown fix was confirmed on 10 fresh seeds.
- **The breakdown fix was designed after I saw the failures,** then confirmed on seeds it had never seen. The 5-step threshold was not tuned.
- **"Failed" counts cancelled conflicts.** Robots never actually overlapped (the referee prevents it); a "collision" means the planner proposed a move that would have clashed.
- **Nothing here is Amazon data.** The disturbance list and intensities come from reasoning about warehouses. Which factors matter most in a real fleet should be checked with the robotics engineer who suggested this project.

## 7. What I would do next

1. Add maps with dead ends or one-way aisles and re-run, to test PIBT's known weakness.
2. Try a stronger PIBT-based method (LaCAM) and a C++ port of PIBT's inner loop.
3. Replace uniform goals with real order patterns, and add queues at stations.
4. Ask the engineer which disturbances to rank and at what intensity.

## 8. Reproduce everything

```
pip install -r requirements.txt && pip install -e .
pytest && ruff check .
python -m study.runner experiments/m5_final_density.toml --workers 8      # Problem 1 (density)
python -m study.runner experiments/m5_scale_budgeted.toml --workers 6     # Problem 1 (1,000 robots)
python -m study.runner experiments/m6_disturbances.toml --workers 3       # Problem 3
python -m study.runner experiments/m8_breakdown_mitigation.toml --workers 8
python -m study.runner experiments/m7_replan_rules_incremental.toml --workers 4   # Problem 2
python -m study.viz --compare prioritized_tuned pibt_tuned --robots 136 --steps 100 --every 2
```

The tuning journey (six rounds, what failed and why) is in `docs/DECISIONS.md`. Four side-by-side GIFs are in `docs/figures/`: `gif1` (naive vs default vs tuned), `gif2` (crowded floor), `gif3` (closed cells), `gif4` (breakdowns).

## 9. Quick answers

- *"What did you build?"* A simulator and test bench for multi-robot planning, two planners, four disturbances, replan rules, and a measured recommendation. Over 150 tests protect the referee and the metrics.
- *"Why can I trust the charts?"* A collision referee with randomised property tests, per-robot seeded goal streams so every planner gets identical work, an audit that every counted task is a real arrival, and tuning on different seeds than evaluation.
- *"What surprised you?"* Tuned prioritized planning beat PIBT in the middle range; and the cheap "replan only what broke" design was unsafe. Also that PIBT's greedy rule gets stuck behind a broken robot, and that a 5-line fix removed most of the damage.
- *"What would you do differently?"* Test maps with dead ends earlier, and port the hot loop to C++ to get real compute numbers.
