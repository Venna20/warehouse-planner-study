# Project context

**Status:** All milestones M1 to M7 built and measured. Findings and recommendation: `docs/DECISION_MEMO.md`. Open items: maps with dead ends, LaCAM, C++ port, real order patterns, validating disturbances with the robotics engineer.

## 1. What and why

**What:** A simulation study of multi-robot planning in a warehouse: how planners behave as the fleet scales (10 to 1,000 robots) and as the world gets messier (more variables, changing more often).

**Why it exists:** A robotics engineer advised studying task allocation in robotics (assigning tasks to robots) and making it harder by (1) scaling robots and tasks and (2) increasing the number of variables and how often each changes. This project turns that into a measurable study.

**Why it is useful:** It exercises the skills a robotics-planning team uses (modeling, algorithms, experiment design, evidence-based decisions). It is a decision study, so what matters is the choice made and why, not the amount of code.

**Deliverable:** A short decision memo with charts: which planner and replan rule to use, when, and why, with the numbers and the conditions under which it breaks. The key sentence: "I chose X over Y because at density D it gave P% more throughput within T ms, and it breaks when Z."

## 2. The project record (three problems)

| # | Problem | Sharpened wording | Status |
|---|---|---|---|
| 1 | Scale | Keep a lifelong multi-robot planner working from 10 to 1,000 robots without collisions, deadlocks, timeouts, or throughput collapse. (Robots do not share one plan; one planner computes safe moves for all.) | Answered for our maps: PIBT works to 1,000 robots (0 failures, about 15 ms/step in Python). Tuned prioritized planning wins by 8 to 15% at 5 to 20% density but collides at 40%+ and its compute grows about quadratically. |
| 2 | Replanning | Minimize how much replanning is needed and decide what to replan when something fails. May largely dissolve under planners like PIBT that plan one step at a time; that is itself a testable question. | Answered for our planners: PIBT needs no rule (recomputes everyone cheaply). For prioritized planning, replan everyone together; the cheaper incremental design was unsafe (12x fewer replans, 78% less throughput, failed every run). |
| 3 | Disturbances | Identify the main factors that disturb a planner in a real warehouse and measure how to optimize against them. Real warehouse factors are not public; ask a robotics engineer which matter most. | Answered for the four simulated factors: permanent breakdowns hurt most, then hot spots, delays, closed cells. A fix for PIBT (treat long-stalled robots as obstacles) raised throughput kept under heavy breakdowns from 15% to 56%. Still needs engineer input on real factors and intensities. |

"Fail" is defined as: a collision or illegal move (must never happen), a deadlock (no progress for N steps), a timeout (planner exceeds its time budget), or throughput collapse.

Revisit this record after both axes are explored: modify, split, or close problems depending on what the evidence shows.

## 3. The system (color map)

- **Gray (fixed testbed):** Scenario (map, robot count, seed), Task source (random goals), Simulator, Metrics. Code is written once; only the scenario settings are swept.
- **Purple (options compared):** Planner, Replan rule. Interchangeable implementations behind one interface.
- **Orange (stress):** Disturbances, switched on/off and dialed up/down.
- One run: scenario + planner + replan rule + disturbance → simulator → metrics.

## 4. Glossary

| Term | Plain meaning |
|---|---|
| Agent | A robot |
| Time step | One tick. Each robot can move one cell or wait. |
| Conflict | Two robots in one cell at the same tick, or swapping cells |
| Deadlock / livelock | Robots block each other forever / keep moving without progress |
| Throughput | Tasks completed per time step. The main score. |
| Density | Robots divided by free cells. The main driver of jams. |
| Optimal vs suboptimal | The very best answer vs a good-enough answer found fast. At scale, nearly everything used is suboptimal. |
| Lifelong | A robot gets a new goal the moment it finishes one |
| Replanning | Recomputing routes after something changes |
| Assigner vs planner | Assigner decides where a robot goes next. Planner decides how to get there safely. |
| MRTA | Multi-robot task allocation: which robot does which task |
| MAPF | Multi-agent path finding: collision-free routes for many agents on a map |

## 5. Planner options (Problem 1) and why

| Option | Idea | Good | Bad | Role |
|---|---|---|---|---|
| Independent A* | Each robot plans alone | Trivial | Collisions | Show it fails (the `unsafe_shortest_path` sanity planner plays this role) |
| Prioritized planning | Robots plan one at a time and reserve cells in space-time | Simple, intuitive | Slow at scale, priority order matters | Baseline (M2) |
| Windowed planning | Avoid conflicts only in the next few steps | Predictable compute | Can deadlock | Optional (M4) |
| CBS | Search for the best conflict-free combination | Optimal | Too slow beyond tens of robots | Read only |
| PIBT | Plan one step at a time with priorities that can be inherited | Very fast | Can livelock, no completion guarantee | Main comparison (M3) |
| LaCAM | Search built on PIBT | Fast, more reliable, reported to solve up to 1,000 agents quickly on benchmarks | Complex | Stretch or read only |
| Learning-based | Neural policies | Research frontier | Hard to train and trust | Skip for now |

## 6. Why random goals

Random goals are a controlled stimulus: they remove the assignment problem so differences come only from the planner; they are reproducible (same seed, same workload); they are standard in the League of Robot Runners competition (a competition sponsored by Amazon Robotics), so results are comparable to published work; and uniform goals make robots cross the whole map, which is hard traffic. The limit: real orders are not uniform. Later add skewed distributions (hot spots) as a disturbance. Each robot has its own seeded goal stream so the k-th goal is identical across planners.

## 7. How to scale

Three dials: robot count, map size, density. Keep the map fixed and sweep density (about 5, 10, 20, 30, 40 percent of free cells). Expect throughput to rise, plateau, then fall as jams take over; the turning point (the "knee") is a main finding. Also track planner compute time per step. It has not been established how Python performs at 1,000 robots; hitting a limit is itself a result and the motivation to port hot loops to C++ later.

## 8. Testing (three layers)

1. Correctness tests: legal moves, no collisions ever, single robot takes the shortest path, same seed gives identical results.
2. Experiment hygiene: same instances for every planner, 5–10 seeds per setting, discard warm-up, report mean with spread, change one thing at a time.
3. Eyeball tests: render GIFs and watch for deadlocks.

## 9. Replanning strategies (Problem 2)

| Strategy | Meaning | Tradeoff |
|---|---|---|
| Replan everyone | Start over | Best quality, expensive, changes every route |
| Replan affected only | Only robots whose reserved paths touch the problem | Cheaper, needs a conflict check |
| Local repair | Nearby robot waits or sidesteps | Cheapest, can cascade into jams |
| Periodic window | Replan every k steps for the next W steps | Predictable compute |
| Event-triggered | Replan only when deviation passes a threshold | Middle ground |

## 10. Disturbances (Problem 3)

| Disturbance | Simulation | Cost |
|---|---|---|
| Delays | Each step a robot fails to move with probability p | Cheap |
| Breakdown | Robot stops for T steps or forever | Cheap |
| Blocked cell | Cell blocked for a period (spill, person) | Cheap |
| Hot spots and surges | Skewed goal distribution | Cheap |
| Station queues | Stations with limited capacity | Medium |
| Battery | Robots go to charge | Medium |
| Turning and acceleration | Rotation time, speed limits | Medium to hard |
| Sensing and communication errors | Dropped or late messages | Hard on a grid |

The real factors in production warehouses are not public. The list above comes from research and reasoning, to be validated with the robotics engineer.

## 11. Milestones

| Step | Build | Done when | Answers |
|---|---|---|---|
| M0 (1–2 days) | Setup, learn vocabulary | Tests pass, can explain the system map | none yet |
| M1 (3–4 days) | Gray testbed | Correctness tests pass, GIF looks right | foundation |
| M2 (2 days) | Prioritized planner, density sweep | Throughput chart with a knee | Problem 1 baseline |
| M3 (3–4 days) | PIBT, same sweep | Both planners on one chart | Problem 1 |
| M4 (optional) | Windowed planning or one-way aisles | Another line on the chart | Problem 1 |
| M5 (2–3 days) | Disturbances, no replan rule | Damage curve per disturbance | Problem 3 |
| M6 (2–3 days) | Compare replan strategies | Table of replans, compute cost, throughput lost | Problem 2 |
| M7 (2 days) | Write-up | Decision memo | All three |

Roughly 3–4 weeks part-time. Axis 1 = M1–M4, Axis 2 = M5–M6. Expected size: about 1,500–2,500 lines of Python including tests.

## 12. Coding vs optimizing

This is an optimization study built on a testbed. The instrument must be trustworthy (a buggy collision checker makes every chart meaningless). "Optimal" has no single answer: throughput, planning time, robustness, and stability pull in different directions, so the project is only a project if the choice is justified with evidence.

## 13. Known unknowns and honesty notes

- Python performance at 1,000 robots has not been benchmarked.
- Most papers listed below were only read at the abstract level; verify before citing specifics.
- League of Robot Runners: current-year status is unverified.
- It is not established which planning methods any production fleet uses; do not claim that PIBT or LaCAM are used in production without a source.
- Real warehouse disturbance factors are not public.

## 14. References to verify before citing

- Gerkey and Matarić: taxonomy of multi-robot task allocation (ST/MT, SR/MR, IA/TA). Korsah et al.: iTax extension.
- PIBT (priority inheritance with backtracking) and LaCAM / LaCAM*: Keisuke Okumura and coauthors.
- League of Robot Runners (Amazon Robotics sponsored competition; Fulfillment and Sortation maps; objective: maximize completed tasks; per-step planning time limits).
- MovingAI MAPF benchmark maps.
- CBBA (consensus-based bundle algorithm) for decentralized allocation.
- Tools worth knowing: OR-Tools (vehicle routing), SimPy (discrete-event simulation), RWARE and POGEMA (learning environments), Open-RMF (ROS 2 fleet management), VDA5050.

## 15. Possible later work

- Port a planner's hot loop to C++.

## 16. Problem record changelog

- v1: three problems recorded; all open.
- v2: first evidence for Problem 1 on the 33x21 warehouse (up to 136 robots): untuned PIBT clearly beats untuned prioritized planning. Status stays Open: 1,000 robots, tuning and other maps are untested.
- v3: all three problems answered for the simulated setup (see the memo). Caveats: one map family, uniform goals, Python timings, few seeds for scale and disturbances.
