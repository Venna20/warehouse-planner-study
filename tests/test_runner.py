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


def _tiny_cfg(**changes):
    cfg = load_config(SMOKE).quick()
    cfg.n_steps, cfg.warmup_steps = 60, 10
    cfg.densities, cfg.robot_counts = None, [6, 10]
    cfg.planners = ["pibt_tuned", "prioritized:window=8"]
    cfg.seeds = [0, 1]
    for key, value in changes.items():
        setattr(cfg, key, value)
    return cfg


def test_parallel_run_gives_the_same_rows_as_serial(tmp_path):
    cfg = _tiny_cfg()
    serial = pd.read_csv(run_experiment(cfg, tmp_path / "a", quiet=True, workers=1))
    parallel = pd.read_csv(run_experiment(cfg, tmp_path / "b", quiet=True, workers=2))
    timing = [c for c in serial.columns if "ms" in c or "wall" in c]
    pd.testing.assert_frame_equal(serial.drop(columns=timing), parallel.drop(columns=timing))


def test_disturbance_sweep_and_planner_stats_columns(tmp_path):
    cfg = _tiny_cfg(disturbances=["none", "delay:p=0.1", "blocked:rate=0.3"])
    df = pd.read_csv(run_experiment(cfg, tmp_path, quiet=True))
    assert len(df) == 2 * 3 * 2 * 2  # sizes x disturbances x seeds x planners
    assert set(df["disturbance"]) == {"none", "delay:p=0.1", "blocked:rate=0.3"}
    assert {"pl_replans", "idle_fraction", "mean_task_time", "robots_starved"} <= set(df.columns)
    assert (df["pl_replans"] > 0).all()


def test_config_reads_disturbance_names(tmp_path):
    path = tmp_path / "x.toml"
    path.write_text(
        'name = "x"\n[sweep]\nrobot_counts = [3]\nplanners = ["stay"]\n'
        '[disturbance]\nnames = ["none", "delay:p=0.1"]\n'
    )
    assert load_config(path).disturbances == ["none", "delay:p=0.1"]
    path.write_text('name = "x"\n[sweep]\nrobot_counts = [3]\nplanners = ["stay"]\n')
    assert load_config(path).disturbances == ["none"]
