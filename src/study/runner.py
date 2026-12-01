"""Experiment runner (GRAY): read a TOML file, run every combination, write a CSV.

    python -m study.runner experiments/m1_smoke.toml [--quick] [--plot] [--workers 8]

One run = one (density or robot count) x planner x disturbance x seed. Planner and disturbance
entries are "specs": a name with optional options, e.g. ``"prioritized:window=8,priority=starved"``
or ``"delay:p=0.05"``. Results go to ``results/<experiment-name>_<timestamp>.csv``, one row per
run, including the planner's own counters (columns starting with ``pl_``).

``--workers N`` runs the sweep on N processes. Planning-time columns are wall-clock, so for
timing-sensitive experiments keep N well below the number of CPU cores.
"""

import argparse
import time
import tomllib
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from datetime import datetime
from functools import lru_cache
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
    disturbances: list[str] = field(default_factory=lambda: ["none"])
    deadlock_window: int = 50
    stall_window: int = 200

    def validate(self) -> None:
        if (self.densities is None) == (self.robot_counts is None):
            raise ValueError("give exactly one of sweep.densities or sweep.robot_counts")
        if not self.planners:
            raise ValueError("sweep.planners must list at least one planner")
        if not self.seeds:
            raise ValueError("sweep.seeds must list at least one seed")
        if not self.disturbances:
            raise ValueError("disturbance list must not be empty")

    def quick(self) -> "ExperimentConfig":
        """A shrunken copy for tests: first 2 sweep values, first seed, short run."""
        n_steps = min(self.n_steps, 100)
        return ExperimentConfig(
            **{
                **self.__dict__,
                "densities": self.densities[:2] if self.densities else None,
                "robot_counts": self.robot_counts[:2] if self.robot_counts else None,
                "seeds": self.seeds[:1],
                "disturbances": self.disturbances[:2],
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
    names = dist.get("names", [dist.get("name", "none")])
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
        disturbances=list(names),
    )
    cfg.validate()
    return cfg


def build_grid(cfg: ExperimentConfig) -> Grid:
    return _cached_grid(
        cfg.map_type, cfg.width, cfg.height, tuple(sorted(cfg.map_params.items()))
    )


@lru_cache(maxsize=8)
def _cached_grid(map_type: str, width: int, height: int, params: tuple) -> Grid:
    """One Grid object per process, so its distance-map cache is shared across runs."""
    options = dict(params)
    if map_type == "warehouse":
        return warehouse_map(width, height, **options)
    if map_type == "open":
        return open_map(width, height)
    if map_type == "movingai":
        return load_movingai_map(options["path"])
    raise ValueError(f"unknown map type {map_type!r}")


@dataclass(frozen=True)
class _Job:
    index: int
    cfg: ExperimentConfig
    density: float
    n_robots: int
    seed: int
    planner: str
    disturbance: str


def _run_job(job: _Job) -> tuple[int, dict[str, object]]:
    cfg, grid = job.cfg, build_grid(job.cfg)
    scenario = Scenario(
        grid=grid,
        n_robots=job.n_robots,
        seed=job.seed,
        n_steps=cfg.n_steps,
        warmup_steps=cfg.warmup_steps,
        planner_time_limit_ms=cfg.planner_time_limit_ms,
        deadlock_window=cfg.deadlock_window,
        stall_window=cfg.stall_window,
    )
    t0 = time.perf_counter()
    result = Simulator(scenario, get_planner(job.planner), get_disturbance(job.disturbance)).run()
    wall = time.perf_counter() - t0
    row: dict[str, object] = {
        "experiment": cfg.name,
        "map_type": cfg.map_type,
        "width": grid.width,
        "height": grid.height,
        "n_free": grid.n_free,
        "density": round(job.density, 6),
        "n_robots": job.n_robots,
        "planner": job.planner,
        "disturbance": job.disturbance,
        "seed": job.seed,
        "n_steps": cfg.n_steps,
        "warmup_steps": cfg.warmup_steps,
        "planner_time_limit_ms": cfg.planner_time_limit_ms,
        **result.metrics.to_row(),
        **{f"pl_{k}": v for k, v in result.planner_stats.items()},
        "wall_seconds": round(wall, 3),
    }
    return job.index, row


def _make_jobs(cfg: ExperimentConfig, grid: Grid) -> list[_Job]:
    if cfg.densities is not None:
        sizes = [(d, density_to_n_robots(grid, d)) for d in cfg.densities]
    else:
        assert cfg.robot_counts is not None
        sizes = [(n / grid.n_free, n) for n in cfg.robot_counts]
    jobs: list[_Job] = []
    for density, n_robots in sizes:
        for disturbance in cfg.disturbances:
            for seed in cfg.seeds:
                for planner in cfg.planners:  # same scenario for every planner
                    jobs.append(
                        _Job(len(jobs), cfg, density, n_robots, seed, planner, disturbance)
                    )
    return jobs


def run_experiment(
    cfg: ExperimentConfig,
    out_dir: str | Path = "results",
    quiet: bool = False,
    workers: int = 1,
) -> Path:
    """Run the whole sweep and return the path of the CSV written."""
    cfg.validate()
    grid = build_grid(cfg)
    for spec in cfg.planners:  # fail early on typos
        get_planner(spec)
    for spec in cfg.disturbances:
        get_disturbance(spec)
    jobs = _make_jobs(cfg, grid)

    rows: dict[int, dict[str, object]] = {}

    def report(index: int, row: dict[str, object]) -> None:
        rows[index] = row
        if not quiet:
            print(
                f"[{len(rows)}/{len(jobs)}] {str(row['planner']):<34} {str(row['disturbance']):<22}"
                f" robots={row['n_robots']:<5} seed={row['seed']}"
                f"  throughput={row['throughput']:.4f} failed={row['failed']}",
                flush=True,
            )

    if workers <= 1:
        for job in jobs:
            report(*_run_job(job))
    else:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            for index, row in pool.map(_run_job, jobs):
                report(index, row)

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = out / f"{cfg.name}_{stamp}.csv"
    pd.DataFrame([rows[i] for i in sorted(rows)]).to_csv(csv_path, index=False)
    if not quiet:
        print(f"wrote {len(rows)} rows to {csv_path}")
    return csv_path


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Run an experiment sweep from a TOML file.")
    parser.add_argument("config", help="path to an experiment .toml file")
    parser.add_argument("--quick", action="store_true", help="shrink the sweep (for tests)")
    parser.add_argument("--plot", action="store_true", help="also write a throughput chart PNG")
    parser.add_argument("--out-dir", default="results", help="where to write the CSV")
    parser.add_argument("--workers", type=int, default=1, help="number of worker processes")
    args = parser.parse_args(argv)

    cfg = load_config(args.config)
    if args.quick:
        cfg = cfg.quick()
    csv_path = run_experiment(cfg, args.out_dir, workers=args.workers)
    if args.plot:
        from study.plots import plot_throughput_vs_density

        png = csv_path.with_suffix(".png")
        plot_throughput_vs_density(csv_path, png)
        print(f"wrote chart {png}")


if __name__ == "__main__":
    main()
