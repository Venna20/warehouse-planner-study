import pytest

from study.plots import (
    plot_disturbance_damage,
    plot_replan_rules,
    plot_scaling,
    plot_throughput_vs_density,
    plot_tuning,
)
from study.runner import ExperimentConfig, run_experiment


def make_csv(tmp_path, **changes):
    cfg = ExperimentConfig(
        name="t", width=21, height=13, robot_counts=[4, 8], planners=["pibt"], seeds=[0, 1],
        n_steps=60, warmup_steps=10,
    )  # fmt: skip
    for key, value in changes.items():
        setattr(cfg, key, value)
    return run_experiment(cfg, tmp_path, quiet=True)


def assert_png(path):
    assert path.exists() and path.stat().st_size > 2000


def test_density_and_scaling_and_tuning_charts(tmp_path):
    csv = make_csv(tmp_path, planners=["pibt", "prioritized_tuned", "unsafe_shortest_path"])
    for fn in (plot_throughput_vs_density, plot_scaling, plot_tuning):
        out = tmp_path / f"{fn.__name__}.png"
        fn(csv, out)
        assert_png(out)


def test_disturbance_chart(tmp_path):
    csv = make_csv(
        tmp_path,
        planners=["pibt", "prioritized"],
        disturbances=["none", "delay:p=0.1", "delay:p=0.3", "hotspot:q=0.5", "blocked:rate=0.3"],
    )
    out = tmp_path / "d.png"
    plot_disturbance_damage(csv, out)
    assert_png(out)


def test_replan_rule_chart(tmp_path):
    csv = make_csv(
        tmp_path,
        planners=["prioritized:rule=local_wait", "prioritized:rule=affected", "pibt"],
        disturbances=["none", "delay:p=0.2", "breakdown:rate=0.01"],
    )
    out = tmp_path / "r.png"
    plot_replan_rules(csv, out)
    assert_png(out)


def test_disturbance_chart_needs_a_calm_baseline(tmp_path):
    csv = make_csv(tmp_path, planners=["pibt"], disturbances=["delay:p=0.1"])
    with pytest.raises(KeyError):
        plot_disturbance_damage(csv, tmp_path / "x.png")
