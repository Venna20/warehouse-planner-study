# Design decisions log

Add one entry per non-obvious decision: date, decision, alternatives considered, why.

## Initial decisions (project start)

- **Synchronous one-step moves on a 4-connected grid with wait.** Simple, standard in multi-agent path finding research, and comparable with published benchmarks.
- **One-time-step planner interface (`step(obs) -> next cells`).** Fits PIBT directly; prioritized planners keep stored paths internally.
- **Per-robot seeded goal streams.** The k-th goal of each robot is identical across planners, so comparisons are fair.
- **Collisions are resolved by cancelling moves, and counted.** Lets us show a bad planner failing instead of crashing the run.
- **Planner time budget per step, with timeouts counted.** Makes "planner too slow at scale" measurable (Problem 1).
- **Gray first, purple and orange later.** The testbed must be trusted before any experiment is believed.

## M1 implementation decisions (2026-11-30)

- **How one conflict event is counted (`collisions.py`).**
  - A *vertex event* is one cell that two or more robots end in. Three robots into one cell is ONE event, not three. Moving into a cell where another robot stays is a vertex event.
  - A *swap event* is one unordered pair of robots exchanging cells.
  - Only events in the FIRST detection round are counted, i.e. conflicts in what the planner proposed. When cancelling a move leaves a different robot blocked (a cascade), that follow-on is not counted, because that robot's own plan was legal.
  - Each illegal move (not adjacent, out of bounds, into a wall, into a blocked cell) counts once in `illegal_moves` and is NOT also counted as a collision. Illegal moves are cancelled before conflict checking.
  - Waiting is always legal, even in a cell that just became blocked.
- **Following is allowed; rotations are allowed.** A robot may move into a cell another robot leaves in the same step. A cycle of three or more robots rotating (A to B's cell, B to C's, C to A's) is also allowed, since it creates no vertex or swap conflict. Some research setups forbid it; we can add a flag if needed.
- **Resolution loop.** Cancel the moves of every robot involved in a conflict, re-check, repeat. Each round cancels at least one moving robot, so it terminates in at most n rounds.
- **Goal fairness detail.** A new goal is one uniform draw over free cells excluding the robot's current cell, taken from that robot's own stream. A robot is always standing on its previous goal when it draws the next one, so the k-th goal is the same for every planner.
- **Random streams.** `numpy.random.SeedSequence([scenario seed, stream id, robot id])`. Separate stream ids for start positions, goals, and disturbances, so changing one never shifts another.
- **Planner failure handling.** An exception, a wrong-shaped answer, or a time-limit overrun discards the planner's output and every robot waits that step. Timeouts and errors are counted separately. A planner error also marks the run failed (small addition to the spec's failure list; a crashing planner should not look healthy).
- **Throughput windows.** Throughput counts steps `t >= warmup_steps`; throughput = tasks after warm-up / (n_steps - warmup_steps). The 50-step time series covers the whole run (including warm-up) so warm-up is visible.
- **Deadlock vs stalled throughput.** Deadlock = no robot moved and no task completed for `deadlock_window` consecutive steps while some robot is not at its goal. Stalled throughput = no task completed for `stall_window` consecutive steps (catches livelock: robots move but make no progress).
- **`Scenario.fixed_starts` (optional).** Not in the original spec. It lets tests build exact situations (a deadlock in a corridor, a single robot). Random seeded starts remain the default.
- **Warehouse defaults.** For 33x21, `block_w=7, block_h=3, aisle_w=1` tile the interior exactly (4 x 5 shelf blocks), so there are no awkward double-width aisles.
- **Distance-map cache** is per grid (weak reference), keyed on `(goal, blocked)`, with a size cap so 1,000 robots on a big map cannot eat all memory.

## M2 prioritized planning, first draft (2026-11-30)

- **Windowed, incremental prioritized planning.** Each robot stores a path of up to `window` (default 16) steps. A robot replans only when its path is used up, its goal changed, it was pushed off its path, or a cell ahead became blocked. Everyone else keeps their reservations. Alternative: replan every robot every step (simpler, but far more compute); alternative: plan the whole route to the goal (reservations get stale in a lifelong setting).
- **Reservations.** A cell-at-time is reserved, and so is each move (to forbid swaps). After a path ends, the robot is assumed to stay put (`parked_from`). Following (moving into a cell someone leaves that step) is allowed, matching the collision checker.
- **Priority order = lowest robot id first** (isolated in `_priority_order` so we can tune it later). Only robots that need a plan are ordered; robots keeping a plan are treated as higher priority.
- **Priority bump on failure.** If a robot finds no path, it is moved to the front and the round is redone, up to `max_retries` (default 5). Still failing: it waits and `plan_failures` increases. Chosen because it is the standard cheap fix and keeps the first draft small.
- **Measured first-draft behaviour** (warehouse 33x21, window 16): clean at about 2 percent density; occasional failures and some collisions at 5 to 10 percent; at about 20 percent throughput collapses with deadlocks. Expected weakness: prioritized planning is incomplete, and one test documents a case no priority order can solve.
- **Not yet handled:** `obs.stalled` (M5). Obstacles (`obs.blocked`) are handled.
- **Tuning knobs for the optimisation phase:** `window`, priority rule, `max_retries`.

## M3 PIBT, first draft (2026-11-30)

- **Followed Algorithm 1 of the PIBT paper** (Okumura et al., IJCAI-19), read from the paper's TeX source. Per step: update priorities, sort robots high to low, each robot tries own cell and neighbors closest-to-goal first, asks a blocker to move (priority inheritance), backtracks if the blocker cannot, else stays.
- **Priority reset = "goal changed".** The paper resets priority when an agent is at its goal. Our simulator hands over the next goal at once, so we reset when the goal changes. Tie-breakers (epsilon) are a seeded random permutation; the paper leaves the base choice open. Knob for later.
- **Stalled and blocked** are handled in the planner (stalled robots pre-claim their cell; blocked cells are never candidates). Not in the paper; needed for M5.
- **Recursion** can be as deep as the fleet size, so the recursion limit is raised to `2n + 1000`. A test runs a 1,200-robot chain.
- **First comparison** (`experiments/m3_first_comparison.toml`, warehouse 33x21, 5 seeds, 300 steps, 50 warm-up, 200 ms limit, untuned drafts):
  - PIBT: zero collisions, deadlocks or stalls in all 35 runs. Throughput rises to about 1.5 tasks/step near 30 percent density, then is flat to slightly lower (0.40 to 0.50). Planning under 0.5 ms per step on average even at 136 robots.
  - Prioritized: best at 2 to 5 percent density, below PIBT everywhere; 5 of 5 seeds fail from 20 percent up; mean planning time grows to about 15 ms at 50 percent.
  - **Cautions:** both are untuned first drafts; one map; 5 seeds; at most 136 robots (the map has 273 free cells), so the 1,000-robot goal is not tested yet. The prioritized draft is deliberately simple (fixed id priority), so the gap is likely partly fixable.
  - **PIBT's dead-end weakness did not appear on this map** (aisles form loops). It is demonstrated only by a dead-end test corridor. Other maps may expose it.
- **Audit test** confirms every counted completion is a robot standing on the goal it was given, so the high PIBT throughput is not a counting artifact.

## Tuning both planners (2026-12-01)

**Method.** One scenario family (33x21 warehouse, densities 5, 15, 20, 30 percent), tuning seeds 0 to 9 only. The final comparison uses seeds 100 to 119 so tuned settings are judged on data they never saw. Each round changes few things; every round's config is in `experiments/m4_tune_round*.toml`.

**Prioritized planning: what the rounds taught us** (mean throughput, tasks per step)
1. *Round 1, one knob at a time.* The window mattered most: window 32 doubled throughput at 5 percent density (0.585 vs 0.275), windows 4 and 8 were terrible (0.04 to 0.08). Priority rule and retries did little. Every variant still failed at 15 percent and above.
2. *Round 2, finite `hold`.* Treating a robot as parked forever where its path ends makes robots whose window ended mid-aisle block everyone. Reserving the cell for only a few steps (`hold`) lifted throughput to about 0.61 at 5 percent but collisions exploded (the old guarantee was gone).
3. *Rounds 3 and 4, graceful shortening and hold-feasible path ends.* Both are sensible and kept (options `shorten`, `hold`), but did not remove the collisions. Diagnosis: replanning only some robots against OLD committed paths of others can box a robot in with no legal move, and one failure cascades.
4. *Round 5, `scope=all`.* Replan the whole fleet together whenever anyone needs a plan. Zero failures at 5 and 15 percent with `priority=starved`, and throughput above PIBT there. Compute rose about 10x to 100x.
5. *Round 6, finalists on 10 seeds.* `max_retries=30` (bump a failing robot to the front up to 30 times) removed the last failures at 20 and 30 percent. Window 12 was worse, window 24 no better than 16 and much slower.
- **Chosen: `prioritized_tuned` = `scope=all, priority=starved, max_retries=30`, window 16, hold forever.**
- Honest note: `scope=all` trades compute for reliability, which is exactly the Problem 1 trade-off. The budget option (`budget_ms`) keeps it usable at large fleets.

**PIBT: nothing much to tune.** Seven variants of start priority (`tiebreak=random|id|distance`) and tie handling (`ties=empty_first|random`) landed within about 3 percent of each other, inside seed noise. `ties=random` was slightly higher at 30 percent density but needs about 1.6x the compute. **Chosen: `pibt_tuned` = `tiebreak=distance`** (the paper's PIBT+ start order; best or equal and no extra cost). Tuning headroom for PIBT in this setting is essentially zero, and that is itself a finding.

**Other decisions**
- *Untimed preprocessing:* before the first step the simulator pre-computes distance maps for every robot's first goal (like the heuristic tables real planners are given). Later new-goal maps are computed during the run and counted in planning time, for both planners equally.
- *Planner variants as text specs* (`name:key=value`), with aliases for the tuned ones, so each experiment file shows exactly what was run.
- *Parallel runs* use processes; planning-time columns are wall-clock, so timing-sensitive studies use fewer workers than CPU cores.

## Replan rules, disturbances, scale and the breakdown fix (2026-12-01)

- **Replan rules are advice about EXTRA robots.** Robots whose own plan is broken always replan. A rule (`local_wait`, `affected`, `all`, `periodic`) says who else does. A robot about to bump into a stalled robot but not chosen simply waits one step.
- **Finding:** with the tuned `scope=all`, everyone already replans together, so the four rules are identical. The rule only matters for the incremental design (`scope=stale`), which turned out unsafe (see memo). Documented in `experiments/m7_*`.
- **Disturbances** are seeded, registered by name, and their first numeric option is the "intensity" the charts read. Intensity 0 gives exactly the calm run (tested). Hot spots plug into the goal distribution; `hotspot:q=0` reproduces the baseline goal stream exactly.
- **1,000-robot test** uses a 129x81 map, 150 steps, 30 warm-up, 3 seeds, and a 1 second per-step budget for prioritized planning (`budget_ms`: robots not planned in time wait). Short runs mean per-robot counts like "starved robots" are not meaningful there; throughput is.
- **PIBT `stall_memory`:** plain PIBT waits behind a broken robot forever because staying always looks closer than a detour. Treating a robot stalled for 5 steps in a row as an obstacle in the distance maps fixed most of the damage. Alias `pibt_robust`. Designed after seeing failures on seeds 100 to 104, confirmed on fresh seeds 200 to 209 (wins 10 of 10 at every breakdown level). The threshold 5 was not tuned.
- **Chart conventions:** colour = algorithm, line style = variant, validated palette, one axis per chart. Curated charts and four GIFs are committed under `docs/figures/` (generated results under `results/` are not).
