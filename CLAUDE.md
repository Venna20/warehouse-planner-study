# Warehouse planner study: project memory

Read `docs/PROJECT_CONTEXT.md` for the full background before giving substantive help. This file is the short version.

## What this is
A portfolio project: an optimization study of multi-robot planning in a warehouse simulator: how planners behave as the fleet scales from 10 to 1,000 robots and as disturbances and change frequency increase. The deliverable is a justified recommendation backed by experiments, not a big tool.

## The three problems (the project record, see docs/PROJECT_CONTEXT.md for status)
1. Scale: keep a planner working from 10 to 1,000 robots without collisions, deadlocks, timeouts, or throughput collapse.
2. Replanning: reduce replanning needs, and decide what to replan when something fails.
3. Disturbances: find the major factors that disturb a planner in a real warehouse and optimize against them.

## Color map
- Gray (fixed testbed): scenario, task source, simulator, metrics. Code in `src/study/` (grid, maps, pathing, scenario, tasks, collisions, simulator, metrics, runner, plots, viz).
- Purple (options being compared): planners (`planners/`), replan rules (`replan.py`).
- Orange (stress): disturbances (`disturbances/`).
- One experiment = scenario + planner + replan rule + disturbance, producing metrics.

## Working conventions
- Explain TOP-DOWN: what we are doing, why, how, and the options considered. Define jargon on first use and assume the reader is new to robotics.
- Purple and orange parts are now built (prioritized planning, PIBT, replan rules, four disturbances). For anything new, explain the idea first (concept, why, alternatives), then build it in small steps. Keep the code explainable line by line, so the memo and docs/DECISIONS.md explain each choice in plain words.
- Never trust a chart until the correctness tests pass. Change one thing at a time in experiments. Use the same seeds and instances across planners.
- State uncertainty honestly. Check facts on the web; never invent papers, numbers, or claims about what any company uses.
- Log every non-obvious design decision in `docs/DECISIONS.md`. Update problem statuses in `docs/PROJECT_CONTEXT.md` when evidence arrives.

## Conventions
Python 3.11+, src layout, package `study`, type hints, ruff, pytest. Coordinates are `(x, y)`. Synchronous one-step moves (4-neighbors + wait). Randomness only through seeded `numpy.random.Generator`. Run `pytest` and `ruff check` before every commit. Never force-push. Never commit secrets or generated results.

## Commands
- Tests: `pytest`
- Lint: `ruff check .`
- Smoke experiment: `python -m study.runner experiments/m1_smoke.toml`
- Parallel sweep: add `--workers N`. Charts: `python -m study.plots <kind> csv png`. GIFs: `python -m study.viz --compare ...`.
- Planner/disturbance variants are spec strings, e.g. `prioritized:window=8` or `delay:p=0.05`; tuned names: `prioritized_tuned`, `pibt_tuned`. Tune on seeds 0-9, evaluate on seeds 100+.

## Milestones (all built; see docs/DECISION_MEMO.md for results)
M0 learn and set up, M1 testbed (gray), M2 prioritized-planning baseline plus density sweep, M3 PIBT plus same sweep, M4 optional windowed planning or one-way aisles, M5 disturbances, M6 replan strategies, M7 write-up (decision memo). Current status: see the top of `docs/PROJECT_CONTEXT.md`.
