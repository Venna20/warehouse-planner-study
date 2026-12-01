# Multi-robot planning at scale: a planner study

![CI](https://github.com/Venna20/warehouse-planner-study/actions/workflows/ci.yml/badge.svg)

**A simulation study of how to move a fleet of 10 to 1,000 warehouse robots safely and efficiently, and what breaks when the fleet grows or things go wrong.** It is a portfolio project: a trustworthy test bench, two planners built and tuned from scratch, four kinds of disturbance, replanning strategies, and a written recommendation backed by measurements.

![Three planners on the same scenario: naive, default prioritized planning, and tuned PIBT](docs/figures/gif1_naive_vs_default_vs_tuned.gif)

*The same 27 robots and the same errands, three planners. Dark blocks are shelves, coloured dots are robots, and each "x" is that robot's goal. Left: robots ignore each other and jam. Middle: untuned prioritized planning. Right: tuned PIBT.*

## The result in one minute

- **Use PIBT as the default planner** (with a small fix for broken robots). It handled **1,000 robots with no collisions or deadlocks** at about 15 ms per step, even in plain Python.
- **Tuned prioritized planning wins in the middle range.** At 5% to 20% of floor cells occupied it completes **8% to 15% more tasks** than PIBT (it won in 20 of 20 test seeds), but it needs 20 to 100 times the compute. At 40% to 50% density it collides in every run, and PIBT wins.
- **Replanning:** for prioritized planning, replan *everyone together*. The cheaper "only replan whoever's path broke" design used 12 times fewer replans but failed every run.
- **What disturbs a planner most:** robots that break down and stay stopped, then crowding at a few stations, then random delays, then closed cells. A simple change to PIBT (go around robots that have been stuck for 5 steps) raised the throughput it kept under heavy breakdowns from **15% to 56%**.

> *I chose PIBT over tuned prioritized planning because at 40% to 50% density it completed 12% to 31% more tasks, in about 1 to 1.6 ms per step instead of 270 to 650 ms, and never failed, while prioritized planning failed every run. It breaks when robots stop permanently in aisles, unless it treats them as obstacles. Prioritized planning wins by 8% to 15% at 5% to 20% density, at 20 to 100 times the compute.*

The full write-up, with every table and the limits of the study, is in **[docs/DECISION_MEMO.md](docs/DECISION_MEMO.md)**.

## The problem, in plain words

A warehouse floor is a grid. Shelves are walls. Hundreds of robots drive between shelves and each has an errand: go to a spot, then get a new random errand. Each step, every robot moves one cell or waits. A **planner** decides every robot's next cell so that no two robots collide or block each other forever.

The questions:

1. **Scale.** Can one planner keep working as the fleet grows from 10 to 1,000 robots, without collisions, deadlocks, timeouts, or throughput collapse?
2. **Replanning.** How much recomputing is really needed, and what should be recomputed when something goes wrong?
3. **Disturbances.** What disturbs a planner most, and how can we protect it?

**The score is throughput:** tasks completed per step. **Density** is robots divided by free cells, and it is the main driver of traffic jams.

## What is in this repository

```
 Scenario (map, robots, seed) ──► Simulator ──► Metrics
 Errands (random goals)      ──►     ▲
                                     │ asks each step
        Planner + Replan rule ───────┤
        Disturbance ─────────────────┘
```

| Part | What it is | Where |
|---|---|---|
| **Test bench** | Grid and warehouse maps, per-robot seeded errands, a collision *referee*, the step-by-step simulator, metrics, experiment runner, charts, GIFs | `src/study/` |
| **Planner 1: prioritized planning** | Robots are ranked; each plans a route in space and time that avoids cells reserved by higher-ranked robots | `src/study/planners/prioritized.py` |
| **Planner 2: PIBT** | No routes. Each step every robot picks its next cell and asks anyone in the way to move aside (priority inheritance with backtracking) | `src/study/planners/pibt.py` |
| **Replan rules** | `local_wait`, `affected`, `all`, `periodic`: who recomputes when something goes wrong | `src/study/replan.py` |
| **Disturbances** | `delay`, `breakdown`, `blocked`, `hotspot` | `src/study/disturbances/` |
| **Experiments** | One TOML file per study, all reproducible | `experiments/` |

Two naive planners (`stay`, `unsafe_shortest_path`) exist only to prove the test bench catches problems.

### How the planners were improved
Tuning used seeds 0 to 9. Results were judged on seeds 100 and up, which tuning never saw.

- **PIBT:** seven variants of its start priorities and tie-breaking all landed within about 3% of each other, so it has almost no tuning headroom. The one change that mattered was `stall_memory` (see Problem 3 below).
- **Prioritized planning needed real work:** a window of 16 to 32 steps instead of 4 to 8; replanning *everyone together* instead of only robots whose path ran out; giving priority to the robot that has waited longest; and retrying up to 30 times by moving a stuck robot to the front. This took it from failing at 10% density to matching or beating PIBT up to 30%.
- The six tuning rounds, including the ideas that did *not* work, are in [docs/DECISIONS.md](docs/DECISIONS.md).

## How it was tested

**Is the instrument right?** 152 automated tests, including:
- The collision referee against 600 randomised cases (robots never overlap or enter walls).
- Every planner gets exactly the same errands, however fast it is.
- An audit that every counted task is a robot really standing on its goal.
- A single robot arrives in exactly the shortest-path number of steps.
- Same seed gives identical results, and parallel runs match serial runs.
- Zero disturbance intensity reproduces the calm run exactly.
- Known weaknesses are tested on purpose (for example PIBT getting stuck in a dead-end corridor).

**Is the comparison fair?** Same scenarios and seeds for every planner. Tuning and judging used different seeds. The breakdown fix was confirmed on 10 fresh seeds it had never seen. A run counts as **failed** if there is any collision, illegal move, deadlock, timeout, or 200 steps without a finished task.

## Results

### Problem 1: scale

![Density comparison](docs/figures/01_density_comparison.png)

*33x21 warehouse, 20 held-out seeds. Orange: prioritized planning. Blue: PIBT. Dashed: default settings. Solid: tuned.*

| Density (robots) | PIBT | Prioritized (tuned) | Prioritized runs failed |
|---|---|---|---|
| 5% (14) | 0.60 | 0.65 | 0% |
| 10% (27) | 0.94 | 1.08 | 0% |
| 20% (55) | 1.35 | 1.55 | 0% |
| 30% (82) | 1.49 | 1.55 | 10% |
| 40% (109) | 1.53 | 1.37 | 100% |
| 50% (136) | 1.45 | 1.11 | 100% |

*(tasks per step; PIBT never failed in any run)*

![Scaling to 1,000 robots](docs/figures/02_scaling_to_1000_robots.png)

*129x81 warehouse, 3 seeds. Prioritized planning had a 1 second budget per step.*

| Robots | PIBT: tasks/step | PIBT: ms per step | Prioritized: tasks/step | Prioritized: ms per step | Prioritized failed |
|---|---|---|---|---|---|
| 100 | 1.21 | 3.0 | 1.31 | 9 | 0% |
| 500 | 3.99 | 11.6 | 4.75 | 372 | 67% |
| 1,000 | 4.01 | 14.8 | 0.02 | 1,005 | 100% |

### Problem 3: disturbances

![Disturbance damage](docs/figures/03_disturbance_damage.png)

*65x41 warehouse, 100 robots. Top row: share of calm-world throughput kept. Bottom row: share of runs that failed.*

| Disturbance (heavy setting) | PIBT keeps | Prioritized keeps |
|---|---|---|
| Permanent breakdowns | 13% (and deadlocks) | 36% |
| Hot spots (90% of goals at 6 stations) | 48% | 27% (and collides) |
| Delays (20% chance per step) | 71% | 61% (and collides) |
| Closed cells (up to 20 at a time) | 83% | 83% |

**Optimising against breakdowns.** Plain PIBT waits behind a broken robot forever, because staying put always looks closer to the goal than a detour. Treating a robot stalled for 5 steps as an obstacle fixes most of it:

![Breakdown mitigation](docs/figures/05_breakdown_mitigation.png)

| Fresh seeds | Plain PIBT keeps | With the fix | Fix wins in |
|---|---|---|---|
| 0.0005 breakdown rate | 40% | 79% | 10 of 10 seeds |
| 0.002 breakdown rate | 15% | 56% | 10 of 10 seeds |

### Problem 2: replanning

![Replan rules](docs/figures/04_replan_rules_incremental.png)

PIBT needs no rule: it recomputes every robot's next move every step. For prioritized planning, the cheap incremental design (about 8 searches per step instead of about 100) failed every run, even without disturbances, and kept only 22% of the throughput, because old committed paths can box a robot in. **Replan everyone together;** once you do, the choice of rule stops mattering.

### More GIFs
[Crowded floor, 50% density](docs/figures/gif2_crowded_50pct_density.gif) | [Closed cells](docs/figures/gif3_blocked_cells.gif) | [Robot breakdowns (red rings)](docs/figures/gif4_breakdowns.gif)

## Limits (please read)

- **One kind of map:** regular shelf blocks with many loops. PIBT's known weakness, dead ends, never appears here, though a test shows it does get stuck in a dead-end corridor.
- **Uniform random goals** (plus a hot-spot variant). Real orders are not uniform.
- **Python timings on one laptop,** with runs in parallel. They show how cost *grows*, not production speed.
- **The prioritized planner is my own implementation,** so the result is "this implementation, tuned this way".
- **Few seeds in the scale and disturbance studies** (3 to 5). The density study used 20.
- **"Failed" is strict:** a collision means the planner *proposed* a clash and the referee cancelled it. Robots never actually overlapped.
- **No real warehouse data.** The disturbance list and intensities come from reasoning, not from any company's fleet.

## Run it yourself

```
python -m venv .venv
# Windows: .venv\Scripts\activate      macOS/Linux: source .venv/bin/activate
pip install -r requirements.txt && pip install -e .

pytest                       # 152 tests
ruff check .                 # lint

python -m study.runner experiments/m1_smoke.toml --plot                   # 1-minute smoke test
python -m study.runner experiments/m5_final_density.toml --workers 8      # the density study
python -m study.plots scaling results/<file>.csv chart.png                # density | scaling | disturbance | replan | tuning
python -m study.report results/<file>.csv --index planner --columns density --value throughput
python -m study.viz --compare prioritized_tuned pibt_tuned --robots 55 --steps 100 --every 2   # side-by-side GIF
```

Planners and disturbances in experiment files are text like `prioritized:window=8,priority=starved` or `delay:p=0.05`. Tuned versions have short names: `prioritized_tuned`, `pibt_tuned`, `pibt_robust`. Results are written to `results/` and are not committed.

## Repository layout

```
docs/DECISION_MEMO.md     findings and recommendation (start here)
docs/DECISIONS.md         every design decision, including tuning rounds and dead ends
docs/PROJECT_CONTEXT.md   background, glossary, problem statements and their status
docs/figures/             charts and GIFs used above
experiments/              one TOML file per study (m1 smoke ... m8 mitigation)
src/study/                the package: test bench, planners, disturbances, replan rules
tests/                    152 tests (tests/helpers.py holds test-only planners)
CLAUDE.md                 short project notes for the AI coding assistant used on this project
```

## Milestones

| Step | Build | Status |
|---|---|---|
| M1 | Test bench | done |
| M2 | Prioritized planner and density sweep | done, tuned |
| M3 | PIBT and the same sweep | done, tuned |
| M4 | Large map, 10 to 1,000 robots | done |
| M5 | Disturbances (Problem 3) | done |
| M6 | Replan rules (Problem 2) | done |
| M7 | Decision memo | done |

## Reference

PIBT: K. Okumura, M. Machida, X. Défago, Y. Tamura, *Priority Inheritance with Backtracking for Iterative Multi-agent Path Finding*, IJCAI 2019 (extended version in *Artificial Intelligence*, 2022). [arXiv:1901.11282](https://arxiv.org/abs/1901.11282). This project's PIBT follows the algorithm listing in that paper; the changes are listed in `src/study/planners/pibt.py`.
