"""Experiment runner (GRAY): read a TOML file, run every combination, write a CSV.

    python -m study.runner experiments/m1_smoke.toml [--quick] [--plot] [--out-dir results]

One run = one (density or robot count) x planner x seed. Results go to
``results/<experiment-name>_<timestamp>.csv``, one row per run.
"""

import argparse
import time
import tomllib
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any

import pandas as pd

from study.disturbances import get_disturbance
from study.grid import Grid
from study.maps import density_to_n_robots, load_movingai_map, open_map, warehouse_map
from study.planners import get_planner
from study.scenario import Scenario
from study.simulator import Simulator


@dataclass
class ExperimentConfig:
    name: str
    map_type: str = "warehouse"  # "warehouse" | "open" | "movingai"
    width: int = 33
    height: int = 21
    map_params: dict[str, Any] = field(default_factory=dict)  # e.g. block_w, or path (movingai)
    densities: list[float] | None = None
    robot_counts: list[int] | None = None
    planners: list[str] = field(default_factory=list)
    seeds: list[int] = field(default_factory=lambda: [0])
    n_steps: int = 300
    warmup_steps: int = 50
    planner_time_limit_ms: float | None = None
    disturbance: str = "none"
    deadlock_window: int = 50
    stall_window: int = 200

    def validate(self) -> None:
        if (self.densities is None) == (self.robot_counts is None):
            raise ValueError("give exactly one of sweep.densities or sweep.robot_counts")
        if not self.planners:
            raise ValueError("sweep.planners must list at least one planner")
        if not self.seeds:
            raise ValueError("sweep.seeds must list at least one seed")

    def quick(self) -> "ExperimentConfig":
        """A shrunken copy for tests: first 2 sweep values, first seed, short run."""
        n_steps = min(self.n_steps, 100)
        return ExperimentConfig(
            **{
                **self.__dict__,
                "densities": self.densities[:2] if self.densities else None,
                "robot_counts": self.robot_counts[:2] if self.robot_counts else None,
                "seeds": self.seeds[:1],
                "n_steps": n_steps,
                "warmup_steps": min(self.warmup_steps, n_steps // 5),
            }
        )


def load_config(path: str | Path) -> ExperimentConfig:
    path = Path(path)
    with path.open("rb") as f:
        raw = tomllib.load(f)
    map_t = dict(raw.get("map", {}))
    sweep = raw.get("sweep", {})
    run = raw.get("run", {})
    dist = raw.get("disturbance", {})
    cfg = ExperimentConfig(
        name=raw.get("name", path.stem),
        map_type=map_t.pop("type", "warehouse"),
        width=map_t.pop("width", 33),
        height=map_t.pop("height", 21),
        map_params=map_t,
        densities=sweep.get("densities"),
        robot_counts=sweep.get("robot_counts"),
        planners=sweep.get("planners", []),
        seeds=sweep.get("seeds", [0]),
        n_steps=run.get("n_steps", 300),
        warmup_steps=run.get("warmup_steps", 50),
        planner_time_limit_ms=run.get("planner_time_limit_ms"),
        deadlock_window=run.get("deadlock_window", 50),
        stall_window=run.get("stall_window", 200),
        disturbance=dist.get("name", "none"),
    )
    cfg.validate()
    return cfg


def build_grid(cfg: ExperimentConfig) -> Grid:
    if cfg.map_type == "warehouse":
        return warehouse_map(cfg.width, cfg.height, **cfg.map_params)
    if cfg.map_type == "open":
        return open_map(cfg.width, cfg.height)
    if cfg.map_type == "movingai":
        return load_movingai_map(cfg.map_params["path"])
    raise ValueError(f"unknown map type {cfg.map_type!r}")


def run_experiment(
    cfg: ExperimentConfig, out_dir: str | Path = "results", quiet: bool = False
) -> Path:
    """Run the whole sweep and return the path of the CSV written."""
    cfg.validate()
    grid = build_grid(cfg)
    for name in cfg.planners:  # fail early on typos
        get_planner(name)
    get_disturbance(cfg.disturbance)

    if cfg.densities is not None:
        sizes = [(d, density_to_n_robots(grid, d)) for d in cfg.densities]
    else:
        assert cfg.robot_counts is not None
        sizes = [(n / grid.n_free, n) for n in cfg.robot_counts]

    total = len(sizes) * len(cfg.planners) * len(cfg.seeds)
    rows: list[dict[str, object]] = []
    for density, n_robots in sizes:
        for seed in cfg.seeds:
            for planner_name in cfg.planners:  # same scenario for every planner
                scenario = Scenario(
                    grid=grid,
                    n_robots=n_robots,
                    seed=seed,
                    n_steps=cfg.n_steps,
                    warmup_steps=cfg.warmup_steps,
                    planner_time_limit_ms=cfg.planner_time_limit_ms,
                    deadlock_window=cfg.deadlock_window,
                    stall_window=cfg.stall_window,
                )
                t0 = time.perf_counter()
                result = Simulator(
                    scenario, get_planner(planner_name), get_disturbance(cfg.disturbance)
                ).run()
                wall = time.perf_counter() - t0
                row: dict[str, object] = {
                    "experiment": cfg.name,
                    "map_type": cfg.map_type,
                    "width": grid.width,
                    "height": grid.height,
                    "n_free": grid.n_free,
                    "density": round(density, 6),
                    "n_robots": n_robots,
                    "planner": planner_name,
                    "disturbance": cfg.disturbance,
                    "seed": seed,
                    "n_steps": cfg.n_steps,
                    "warmup_steps": cfg.warmup_steps,
                    "planner_time_limit_ms": cfg.planner_time_limit_ms,
                    **result.metrics.to_row(),
                    "wall_seconds": round(wall, 3),
                }
                rows.append(row)
                if not quiet:
                    m = result.metrics
                    print(
                        f"[{len(rows)}/{total}] {planner_name:<22} density={density:.3f} "
                        f"robots={n_robots:<4} seed={seed}  throughput={m.throughput:.4f} "
                        f"collisions={m.collisions} failed={m.failed}"
                    )

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = out / f"{cfg.name}_{stamp}.csv"
    pd.DataFrame(rows).to_csv(csv_path, index=False)
    if not quiet:
        print(f"wrote {len(rows)} rows to {csv_path}")
    return csv_path


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Run an experiment sweep from a TOML file.")
    parser.add_argument("config", help="path to an experiment .toml file")
    parser.add_argument("--quick", action="store_true", help="shrink the sweep (for tests)")
    parser.add_argument("--plot", action="store_true", help="also write a throughput chart PNG")
    parser.add_argument("--out-dir", default="results", help="where to write the CSV")
    args = parser.parse_args(argv)

    cfg = load_config(args.config)
    if args.quick:
        cfg = cfg.quick()
    csv_path = run_experiment(cfg, args.out_dir)
    if args.plot:
        from study.plots import plot_throughput_vs_density

        png = csv_path.with_suffix(".png")
        plot_throughput_vs_density(csv_path, png)
        print(f"wrote chart {png}")


if __name__ == "__main__":
    main()
