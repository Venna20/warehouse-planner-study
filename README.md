# Multi-robot planning at scale: a planner study

> Private portfolio repo, work in progress. Milestone M1 (the testbed) is done; the planners and disturbances are still to come.

**What this is.** An optimization study of multi-robot planning in a warehouse simulator. How does a fleet of 10 to 1,000 robots get safe, efficient moves, and what breaks as the fleet grows and the world gets messier? The deliverable is a justified recommendation backed by experiments ("I chose X over Y because at density D it gave P% more throughput within T ms, and it breaks when Z"), not a big tool. The code is the instrument.

## Color map

| Color | Meaning | Where |
|---|---|---|
| Gray (done) | Fixed testbed: scenario, task source, simulator, metrics | `src/study/` (grid, maps, pathing, scenario, tasks, collisions, simulator, metrics, runner, plots, viz) |
| Purple (stubs) | Options being compared: planners, replan rules | `planners/`, `replan.py` |
| Orange (stubs) | Stress added to the world: disturbances | `disturbances/` |

One experiment = scenario + planner + replan rule + disturbance, producing metrics.

## Setup

```
python -m venv .venv
# Windows: .venv\Scripts\activate      macOS/Linux: source .venv/bin/activate
pip install -r requirements.txt && pip install -e .
```

## Run things

```
pytest                                                # correctness tests
ruff check .                                          # lint
python -m study.runner experiments/m1_smoke.toml      # smoke experiment -> results/*.csv
python -m study.runner experiments/m1_smoke.toml --plot   # ...and a throughput chart (.png)
python -m study.plots results/<file>.csv chart.png    # chart from an existing CSV
python -m study.viz --planner unsafe_shortest_path --robots 20 --steps 100   # demo GIF -> results/demo.gif
```

Generated files in `results/` are not committed.

## Layout

```
CLAUDE.md                 short project memory for Claude Code
docs/PROJECT_CONTEXT.md   full background, glossary, plan
docs/DECISIONS.md         running log of design decisions
experiments/              TOML sweep definitions
src/study/                the package (see color map)
tests/                    pytest suite (tests/helpers.py = test-only planners)
```

## Milestones

| Step | Build | Done when |
|---|---|---|
| M0 | Setup, learn vocabulary | Tests pass, can explain the system map |
| M1 | Gray testbed | Correctness tests pass, GIF looks right (**done**) |
| M2 | Prioritized planner, density sweep | Throughput chart with a knee |
| M3 | PIBT, same sweep | Both planners on one chart |
| M4 (optional) | Windowed planning or one-way aisles | Another line on the chart |
| M5 | Disturbances, no replan rule | Damage curve per disturbance |
| M6 | Compare replan strategies | Table of replans, compute cost, throughput lost |
| M7 | Write-up | Decision memo |
