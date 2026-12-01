# Multi-robot planning at scale: a planner study

> Private portfolio repo. The testbed, two planners (prioritized planning and PIBT), four disturbances, replan rules, tuning, comparisons and a decision memo are built. Findings are in [docs/DECISION_MEMO.md](docs/DECISION_MEMO.md).

**What this is.** An optimization study of multi-robot planning in a warehouse simulator. How does a fleet of 10 to 1,000 robots get safe, efficient moves, and what breaks as the fleet grows and the world gets messier? The deliverable is a justified recommendation backed by experiments ("I chose X over Y because at density D it gave P% more throughput within T ms, and it breaks when Z"), not a big tool. The code is the instrument.

## Color map

| Color | Meaning | Where |
|---|---|---|
| Gray | Fixed testbed: scenario, task source, simulator, metrics, runner, charts, GIFs | `src/study/` (grid, maps, pathing, scenario, tasks, collisions, simulator, metrics, runner, plots, viz, report) |
| Purple | Options compared: planners (`prioritized`, `pibt`, naive baselines), replan rules | `planners/`, `replan.py` |
| Orange | Stress added to the world: delay, breakdown, blocked cells, hot spots | `disturbances/` |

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
python -m study.runner experiments/m5_final_density.toml --workers 8 --plot   # parallel sweep + chart
python -m study.plots scaling results/<file>.csv chart.png    # density | scaling | disturbance | replan | tuning
python -m study.report results/<file>.csv --index planner --columns density --value throughput   # markdown table
python -m study.viz --planner pibt_tuned --robots 20 --steps 100                                # one-run GIF
python -m study.viz --compare prioritized_tuned pibt_tuned --robots 55 --steps 120     --disturbance "delay:p=0.05" --out results/compare.gif                                      # side-by-side GIF
```

Planners and disturbances in experiment files are written as `name:option=value,...`, for example
`prioritized:window=8,priority=starved` or `delay:p=0.05`. Tuned settings have short names:
`prioritized_tuned`, `pibt_tuned`.

Generated files in `results/` are not committed.

## Layout

```
CLAUDE.md                 short project memory for Claude Code
docs/PROJECT_CONTEXT.md   full background, glossary, plan
docs/DECISIONS.md         running log of design decisions
docs/DECISION_MEMO.md     the findings and the recommendation (start here)
experiments/              TOML sweep definitions (m1 smoke, m4 tuning rounds, m5 final + scale, m6 disturbances, m7 replan rules)
src/study/                the package (see color map)
tests/                    pytest suite (tests/helpers.py = test-only planners)
```

## Milestones

| Step | Build | Status |
|---|---|---|
| M0 | Setup, learn vocabulary | done |
| M1 | Gray testbed | done |
| M2 | Prioritized planner, density sweep | done (tuned) |
| M3 | PIBT, same sweep | done (tuned) |
| M4 | Large map, 10 to 1,000 robots | done (see memo) |
| M5 | Disturbances (Problem 3) | done |
| M6 | Replan rules (Problem 2) | done |
| M7 | Write-up | `docs/DECISION_MEMO.md` |
