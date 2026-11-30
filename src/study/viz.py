"""Animated GIF of a run (GRAY). Works with no screen (headless).

    python -m study.viz --planner unsafe_shortest_path --robots 20 --steps 100

"""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from study.metrics import RunResult  # noqa: E402


def save_gif(result: RunResult, path: str | Path, fps: int = 10, every: int = 1) -> None:
    """Write one GIF frame per ``every`` time steps. Needs ``record_history=True`` in the run."""
    if result.position_history is None or result.goal_history is None:
        raise ValueError("run the simulator with record_history=True to make a GIF")
    grid = result.grid
    walls = np.zeros((grid.height, grid.width))
    for x, y in grid.walls:
        walls[y, x] = 1.0

    fig, ax = plt.subplots(figsize=(max(4.0, grid.width / 4), max(3.0, grid.height / 4)), dpi=80)
    ax.imshow(walls, cmap="Greys", vmin=0, vmax=1.4, origin="upper")  # walls dark, floor white
    ax.set_xticks([])
    ax.set_yticks([])
    colors = plt.get_cmap("hsv")(np.linspace(0, 0.9, max(result.n_robots, 1)))
    p0 = np.asarray(result.position_history[0], dtype=float)
    g0 = np.asarray(result.goal_history[0], dtype=float)
    goals_art = ax.scatter(g0[:, 0], g0[:, 1], marker="x", s=25, linewidths=1.2, c=colors, zorder=2)
    robots_art = ax.scatter(
        p0[:, 0], p0[:, 1], marker="o", s=45, c=colors, edgecolors="black", zorder=3
    )

    frames: list[Image.Image] = []
    for t in range(0, len(result.position_history), every):
        robots_art.set_offsets(np.asarray(result.position_history[t], dtype=float))
        goals_art.set_offsets(np.asarray(result.goal_history[t], dtype=float))
        ax.set_title(f"step {t}")
        fig.canvas.draw()
        frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())).convert("RGB"))
    plt.close(fig)

    frames[0].save(
        path, save_all=True, append_images=frames[1:], duration=int(1000 / fps), loop=0
    )


def main(argv: list[str] | None = None) -> None:
    from study.disturbances import get_disturbance
    from study.maps import warehouse_map
    from study.planners import get_planner
    from study.scenario import Scenario
    from study.simulator import Simulator

    parser = argparse.ArgumentParser(description="Make a demo GIF on the default warehouse map.")
    parser.add_argument("--planner", default="unsafe_shortest_path")
    parser.add_argument("--robots", type=int, default=20)
    parser.add_argument("--steps", type=int, default=100)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--out", default="results/demo.gif")
    args = parser.parse_args(argv)

    scenario = Scenario(warehouse_map(), args.robots, args.seed, args.steps)
    result = Simulator(
        scenario, get_planner(args.planner), get_disturbance("none"), record_history=True
    ).run()
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    save_gif(result, args.out)
    print(result.metrics.summary())
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
