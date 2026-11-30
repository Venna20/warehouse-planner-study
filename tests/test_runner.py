from pathlib import Path

import pandas as pd
import pytest

from study.runner import load_config, main, run_experiment

SMOKE = Path(__file__).parent.parent / "experiments" / "m1_smoke.toml"

EXPECTED_COLUMNS = {
    "experiment", "map_type", "width", "height", "n_free", "density", "n_robots", "planner",
    "disturbance", "seed", "n_steps", "warmup_steps", "planner_time_limit_ms",
    "tasks_completed_total", "tasks_completed_after_warmup", "throughput", "throughput_per_robot",
    "collisions", "illegal_moves", "timeouts", "planner_errors", "planning_ms_mean",
    "planning_ms_p95", "planning_ms_max", "deadlock_detected", "deadlock_step",
    "stalled_throughput", "throughput_series", "failed", "failure_reasons", "wall_seconds",
}  # fmt: skip


def test_smoke_config_loads():
    cfg = load_config(SMOKE)
    assert cfg.name == "m1_smoke" and cfg.planners == ["stay", "unsafe_shortest_path"]
    assert cfg.densities == [0.02, 0.05, 0.1] and cfg.seeds == [0, 1, 2]
    assert (cfg.n_steps, cfg.warmup_steps) == (300, 50)


def test_quick_run_writes_csv_with_expected_columns_and_rows(tmp_path):
    main([str(SMOKE), "--quick", "--out-dir", str(tmp_path), "--plot"])
    csvs = list(tmp_path.glob("m1_smoke_*.csv"))
    assert len(csvs) == 1
    df = pd.read_csv(csvs[0])
    assert EXPECTED_COLUMNS <= set(df.columns)
    assert len(df) == 2 * 2 * 1  # planners x first 2 densities x first seed
    assert set(df["planner"]) == {"stay", "unsafe_shortest_path"}
    assert len(list(tmp_path.glob("*.png"))) == 1


def test_full_row_count_and_same_instances_across_planners(tmp_path):
    cfg = load_config(SMOKE).quick()
    path = run_experiment(cfg, tmp_path, quiet=True)
    df = pd.read_csv(path)
    for _, sub in df.groupby(["density", "seed"]):
        assert sub["n_robots"].nunique() == 1  # same scenario for every planner


def test_robot_counts_sweep(tmp_path):
    cfg = load_config(SMOKE).quick()
    cfg.densities, cfg.robot_counts = None, [3, 6]
    df = pd.read_csv(run_experiment(cfg, tmp_path, quiet=True))
    assert sorted(df["n_robots"].unique()) == [3, 6]


def test_config_errors(tmp_path):
    cfg = load_config(SMOKE)
    cfg.robot_counts = [5]  # both densities and robot_counts given
    with pytest.raises(ValueError):
        cfg.validate()
    cfg = load_config(SMOKE)
    cfg.planners = ["nope"]
    with pytest.raises(KeyError):
        run_experiment(cfg, tmp_path, quiet=True)
