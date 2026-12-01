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
