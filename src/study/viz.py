"""Animated GIFs of runs (GRAY). Work with no screen (headless).

    python -m study.viz --planner pibt_tuned --robots 20 --steps 100
    python -m study.viz --compare prioritized_tuned pibt_tuned --robots 55 --steps 120 \
        --disturbance "delay:p=0.05" --out results/compare.gif

What you see: dark blocks are shelves; white strips are aisles; coloured dots are robots; a small
"x" of the same colour is that robot's goal; red squares are closed cells; a red ring around a
robot means it is broken down or delayed this step. The title shows the step and the number of
tasks finished so far. Side-by-side GIFs run the SAME scenario (same starts, same goals) so any
difference you see comes from the planner.
"""

import argparse
from collections.abc import Mapping
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from study.metrics import RunResult  # noqa: E402


class _Panel:
    """One map drawn on one matplotlib axis; ``show(t)`` redraws it for frame ``t``."""

    def __init__(self, ax: plt.Axes, result: RunResult, label: str, cell_inches: float) -> None:
        if result.position_history is None or result.goal_history is None:
            raise ValueError("run the simulator with record_history=True to make a GIF")
        self.ax, self.result, self.label = ax, result, label
        grid = result.grid
        walls = np.zeros((grid.height, grid.width))
        for x, y in grid.walls:
            walls[y, x] = 1.0
        ax.imshow(walls, cmap="Greys", vmin=0, vmax=1.4, origin="upper")  # walls dark, floor white
        ax.set_xticks([])
        ax.set_yticks([])
        colors = plt.get_cmap("hsv")(np.linspace(0, 0.9, max(result.n_robots, 1)))
        p0 = np.asarray(result.position_history[0], dtype=float)
        g0 = np.asarray(result.goal_history[0], dtype=float)
        point = max(4.0, (cell_inches * 72) ** 2 * 0.6)  # marker area in points^2
        self.goals = ax.scatter(g0[:, 0], g0[:, 1], marker="x", s=point * 0.5, c=colors, zorder=2)
        self.robots = ax.scatter(
            p0[:, 0], p0[:, 1], marker="o", s=point, c=colors, edgecolors="black", zorder=3
        )
        self.rings = ax.scatter(
            [], [], marker="o", s=point * 2.2, facecolors="none", edgecolors="red",
            linewidths=1.6, zorder=4,
        )  # fmt: skip
        self.closed = ax.scatter(
            [], [], marker="s", s=point * 1.6, c="#d62728", alpha=0.75, zorder=1
        )
        done = np.zeros(len(result.position_history), dtype=int)
        for steps_elapsed, _ in result.completion_log:
            done[steps_elapsed:] += 1
        self.done = done

    def show(self, t: int) -> None:
        r = self.result
        assert r.position_history is not None and r.goal_history is not None
        pos = np.asarray(r.position_history[t], dtype=float)
        self.robots.set_offsets(pos)
        self.goals.set_offsets(np.asarray(r.goal_history[t], dtype=float))
        stalled = sorted(r.stalled_history[t]) if r.stalled_history else []
        self.rings.set_offsets(pos[stalled] if stalled else np.empty((0, 2)))
        blocked = sorted(r.blocked_history[t]) if r.blocked_history else []
        self.closed.set_offsets(np.asarray(blocked, dtype=float) if blocked else np.empty((0, 2)))
        self.ax.set_title(f"{self.label}\nstep {t}   tasks done {self.done[t]}", fontsize=10)


def _frames(panels: list[_Panel], fig: plt.Figure, every: int) -> list[Image.Image]:
    n_frames = len(panels[0].result.position_history or [])
    frames: list[Image.Image] = []
    for t in range(0, n_frames, every):
        for panel in panels:
            panel.show(t)
        fig.canvas.draw()
        frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())).convert("RGB"))
    return frames


def save_comparison_gif(
    results: Mapping[str, RunResult], path: str | Path, fps: int = 10, every: int = 1
) -> None:
    """Side-by-side GIF of several runs of the SAME scenario (labels = dictionary keys)."""
    runs = list(results.items())
    if not runs:
        raise ValueError("need at least one run")
    first = runs[0][1]
    for _, r in runs:
        if r.grid.walls != first.grid.walls or r.grid.width != first.grid.width:
            raise ValueError("all runs must use the same map")
        if len(r.position_history or []) != len(first.position_history or []):
            raise ValueError("all runs must have the same number of steps")
    grid = first.grid
    cell_inches = 0.26 if grid.width <= 40 else 0.12
    w = max(3.2, grid.width * cell_inches)
    h = max(2.6, grid.height * cell_inches) + 0.7
    fig, axes = plt.subplots(1, len(runs), figsize=(w * len(runs), h), dpi=80, squeeze=False)
    panels = [
        _Panel(ax, r, label, cell_inches) for ax, (label, r) in zip(axes[0], runs, strict=True)
    ]
    fig.tight_layout()
    frames = _frames(panels, fig, every)
    plt.close(fig)
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=int(1000 / fps), loop=0)


def save_gif(result: RunResult, path: str | Path, fps: int = 10, every: int = 1) -> None:
    """Write one GIF frame per ``every`` time steps. Needs ``record_history=True`` in the run."""
    save_comparison_gif({"run": result}, path, fps, every)


def main(argv: list[str] | None = None) -> None:
    from study.disturbances import get_disturbance
    from study.maps import warehouse_map
    from study.planners import get_planner
    from study.scenario import Scenario
    from study.simulator import Simulator

    parser = argparse.ArgumentParser(description="Make a demo GIF on a warehouse map.")
    parser.add_argument("--planner", default="unsafe_shortest_path")
    parser.add_argument("--compare", nargs="+", help="planner specs to show side by side")
    parser.add_argument("--robots", type=int, default=20)
    parser.add_argument("--steps", type=int, default=100)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--width", type=int, default=33)
    parser.add_argument("--height", type=int, default=21)
    parser.add_argument("--disturbance", default="none")
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument("--every", type=int, default=1, help="draw every Nth step (smaller file)")
    parser.add_argument("--out", default="results/demo.gif")
    args = parser.parse_args(argv)

    grid = warehouse_map(args.width, args.height)
    specs = args.compare or [args.planner]
    results: dict[str, RunResult] = {}
    for spec in specs:
        scenario = Scenario(grid, args.robots, args.seed, args.steps)
        sim = Simulator(
            scenario, get_planner(spec), get_disturbance(args.disturbance), record_history=True
        )
        results[spec] = sim.run()
        print(f"--- {spec}\n{results[spec].metrics.summary()}")
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    save_comparison_gif(results, args.out, fps=args.fps, every=args.every)
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
