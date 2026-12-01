"""Charts from results CSVs (GRAY).

    python -m study.plots density     results/x.csv out.png   # throughput, compute, failures
    python -m study.plots scaling     results/x.csv out.png   # same, against fleet size (log axis)
    python -m study.plots disturbance results/x.csv out.png   # damage curves per disturbance
    python -m study.plots replan      results/x.csv out.png   # replan rules compared
    python -m study.plots tuning      results/x.csv out.png   # tuning variants side by side

Design rules (from the data-viz guidance): colour follows the ALGORITHM (orange = prioritized,
blue = PIBT, grey = naive baseline) and line style follows the VARIANT (dashed = default,
solid = tuned), so every line is distinguishable in greyscale too; one axis per chart; thin
marks; a legend whenever there are two or more series; recessive grid.
"""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")  # draw to files only, so it works with no screen
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from matplotlib.ticker import FormatStrFormatter, MaxNLocator  # noqa: E402

from study.specs import parse_spec  # noqa: E402

BLUE, ORANGE, AQUA, YELLOW = "#257de0", "#f47230", "#00b894", "#f2a600"  # validated palette
GREY = "#8c8c8c"
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
VIOLET = "#6a4ce2"
TUNED_LABEL = "tuned: replan all together"
RULE_COLORS = {
    "local_wait": BLUE,
    "affected": ORANGE,
    "all": AQUA,
    "periodic": YELLOW,
    TUNED_LABEL: VIOLET,
}
FAMILY_LABEL = {
    "delay": "delay chance p (robot fails to move that step)",
    "breakdown": "breakdown rate (chance per robot per step)",
    "blocked": "closing rate (new closed cells per step)",
    "hotspot": "hot-spot share q (goals sent to 6 stations)",
}
_ORDER = ["unsafe_shortest_path", "prioritized", "prioritized_tuned", "pibt", "pibt_tuned"]


def _style(planner: str) -> dict:
    """Colour by algorithm, line style by variant."""
    name = parse_spec(planner)[0]
    tuned = name.endswith(("_tuned", "_robust")) or ":" in planner
    if name.startswith("prioritized"):
        return {"color": ORANGE, "ls": "-" if tuned else "--", "marker": "s"}
    if name.startswith("pibt"):
        return {"color": BLUE, "ls": "-" if tuned else "--", "marker": "o"}
    return {"color": GREY, "ls": ":", "marker": "x"}


def _planners(df: pd.DataFrame) -> list[str]:
    names = list(df["planner"].unique())
    return sorted(names, key=lambda p: (_ORDER.index(p) if p in _ORDER else len(_ORDER), p))


def _setup(ax: plt.Axes, xlabel: str, ylabel: str, title: str) -> None:
    ax.set_xlabel(xlabel, color=INK2)
    ax.set_ylabel(ylabel, color=INK2)
    ax.set_title(title, color=INK, fontsize=11, loc="left")
    ax.grid(color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color("#bbbbbb")
    ax.tick_params(colors=INK2)


def _headroom(ax: plt.Axes) -> None:
    top = ax.get_ylim()[1]
    ax.set_ylim(-0.04 * top, top)  # room so lines sitting at zero stay visible


def _line_panels(df: pd.DataFrame, x: str, xlabel: str, out_png: str | Path, log_x: bool) -> None:
    fig, (ax_tp, ax_ms, ax_fail) = plt.subplots(1, 3, figsize=(16, 4.4))
    for planner in _planners(df):
        sub, style = df[df["planner"] == planner], _style(planner)
        kw = {**style, "label": planner, "linewidth": 1.8, "markersize": 6}
        tp = sub.groupby(x)["throughput"].agg(["mean", "min", "max"])
        ax_tp.plot(tp.index, tp["mean"], **kw)
        ax_tp.fill_between(tp.index, tp["min"], tp["max"], color=style["color"], alpha=0.12)
        ms = sub.groupby(x)["planning_ms_mean"].mean()
        ax_ms.plot(ms.index, ms.values, **kw)
        fail = sub.groupby(x)["failed"].mean() * 100
        ax_fail.plot(fail.index, fail.values, **kw)
    _setup(ax_tp, xlabel, "Throughput (tasks completed per step)", "Throughput")
    ax_tp.text(0.01, 0.015, "line = mean over seeds; band = min to max", transform=ax_tp.transAxes,
               fontsize=8, color=INK2)  # fmt: skip
    _setup(ax_ms, xlabel, "Mean planning time per step (ms, log scale)", "Compute per step")
    ax_ms.set_yscale("log")
    _setup(ax_fail, xlabel, "Runs that failed (% of seeds)", "Failure rate")
    ax_fail.set_ylim(-4, 104)
    ax_fail.text(0.01, 0.015, "failed = collision, deadlock, timeout or stall", fontsize=8,
                 transform=ax_fail.transAxes, color=INK2)  # fmt: skip
    for ax in (ax_tp, ax_ms, ax_fail):
        if log_x:
            ax.set_xscale("log")
            ax.set_xticks(sorted(df[x].unique()))
            ax.get_xaxis().set_major_formatter(matplotlib.ticker.ScalarFormatter())
            ax.tick_params(axis="x", labelrotation=45)
    _headroom(ax_tp)
    ax_tp.legend(title="planner", frameon=False, loc="best")
    fig.tight_layout()
    fig.savefig(out_png, dpi=150, facecolor="white")
    plt.close(fig)


def plot_throughput_vs_density(csv_path: str | Path, out_png: str | Path) -> None:
    """Throughput, planning time and failure rate against density (robots / free cells)."""
    _line_panels(pd.read_csv(csv_path), "density", "Density (robots / free cells)", out_png, False)


def plot_scaling(csv_path: str | Path, out_png: str | Path) -> None:
    """The same three panels against fleet size (log scale), for the 10 to 1,000 robot study."""
    df = pd.read_csv(csv_path)
    _line_panels(df, "n_robots", "Robots in the fleet (log scale)", out_png, True)


# ---------------------------------------------------------------------- disturbances


def _with_disturbance_columns(df: pd.DataFrame) -> pd.DataFrame:
    df = df.copy()
    parsed = df["disturbance"].map(parse_spec)
    df["family"] = parsed.map(lambda p: p[0])

    def level(p: tuple) -> float:
        nums = [v for v in p[1].values() if isinstance(v, int | float) and not isinstance(v, bool)]
        return float(nums[0]) if nums and p[0] != "none" else 0.0

    df["level"] = parsed.map(level)
    return df


def plot_disturbance_damage(csv_path: str | Path, out_png: str | Path) -> None:
    """Per disturbance: % of calm-world throughput kept (top) and % of runs failed (bottom).

    "Kept" is computed per seed against the same planner's calm run (paired), then averaged.
    """
    df = _with_disturbance_columns(pd.read_csv(csv_path))
    calm = df[df["family"] == "none"].set_index(["planner", "seed", "n_robots"])["throughput"]
    families = [f for f in FAMILY_LABEL if f in set(df["family"])]
    fig, axes = plt.subplots(2, len(families), figsize=(4.6 * len(families), 7.2), squeeze=False)
    for col, family in enumerate(families):
        top, bottom = axes[0][col], axes[1][col]
        sub_all = df[df["family"] == family]
        for planner in _planners(df):
            style = {**_style(planner), "label": planner, "linewidth": 1.8, "markersize": 6}
            sub = sub_all[sub_all["planner"] == planner].copy()
            base_rows = df[(df["family"] == "none") & (df["planner"] == planner)].copy()
            sub = pd.concat([base_rows, sub])
            keys = list(zip(sub["planner"], sub["seed"], sub["n_robots"], strict=True))
            sub["kept"] = [
                100 * t / calm[k] if calm[k] > 0 else np.nan
                for t, k in zip(sub["throughput"], keys, strict=True)
            ]
            g = sub.groupby("level")["kept"].agg(["mean", "min", "max"])
            top.plot(g.index, g["mean"], **style)
            top.fill_between(g.index, g["min"], g["max"], color=style["color"], alpha=0.12)
            fail = sub.groupby("level")["failed"].mean() * 100
            bottom.plot(fail.index, fail.values, **style)
        top.axhline(100, color="#bbbbbb", linewidth=0.8)
        _setup(top, "", "Throughput kept (% of calm world)", family)
        _setup(bottom, FAMILY_LABEL[family], "Runs that failed (% of seeds)", "")
        top.set_ylim(bottom=0)
        bottom.set_ylim(-4, 104)
        for ax in (top, bottom):  # few, plain tick labels (breakdown rates are tiny numbers)
            ax.xaxis.set_major_locator(MaxNLocator(5))
            ax.xaxis.set_major_formatter(FormatStrFormatter("%g"))
    axes[0][0].legend(title="planner", frameon=False, loc="lower left")
    fig.tight_layout()
    fig.savefig(out_png, dpi=150, facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------------- replan rules


def _rule_of(planner: str) -> str:
    name, options = parse_spec(planner)
    if name.startswith("pibt"):
        return "PIBT (no rule needed)"
    if name.endswith("_tuned"):  # scope=all: everyone replans together, so the rule is moot
        return TUNED_LABEL
    return str(options.get("rule", "affected"))


def plot_replan_rules(csv_path: str | Path, out_png: str | Path) -> None:
    """Replan rules under each disturbance: throughput, replanning work, collisions, compute."""
    df = pd.read_csv(csv_path)
    df["rule"] = df["planner"].map(_rule_of)
    df = df[df["disturbance"] != "none"]
    df["replans_per_step"] = df["pl_replans"] / df["n_steps"]
    rules = [r for r in [*RULE_COLORS, "PIBT (no rule needed)"] if r in set(df["rule"])]  # noqa: E501
    disturbances = list(df["disturbance"].unique())
    panels = [
        ("throughput", "Throughput (tasks per step)", False),
        ("replans_per_step", "Single-robot replans per step", False),
        ("collisions", "Collisions per run (lower is better)", False),
        ("planning_ms_mean", "Mean planning time per step (ms, log)", True),
    ]
    fig, axes = plt.subplots(1, 4, figsize=(18, 4.6))
    width = 0.8 / len(rules)
    for ax, (col, ylabel, log) in zip(axes, panels, strict=True):
        for r, rule in enumerate(rules):
            vals = [
                df[(df["rule"] == rule) & (df["disturbance"] == d)][col].mean()
                for d in disturbances
            ]
            color = RULE_COLORS.get(rule, GREY)
            hatch = "//" if rule.startswith("PIBT") else None
            xs = np.arange(len(disturbances)) + r * width - 0.4 + width / 2
            ax.bar(xs, vals, width * 0.9, color=color, hatch=hatch, label=rule, edgecolor="white")
        ax.set_xticks(np.arange(len(disturbances)))
        ax.set_xticklabels(disturbances, rotation=20, ha="right", fontsize=8)
        _setup(ax, "", ylabel, ylabel.split(" (")[0])
        if log:
            ax.set_yscale("log")
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, title="replan rule", frameon=False, loc="lower center", ncol=6)
    fig.tight_layout(rect=(0, 0.1, 1, 1))
    fig.savefig(out_png, dpi=150, facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------------- tuning


def plot_tuning(csv_path: str | Path, out_png: str | Path) -> None:
    """One panel per density: every tuning variant's mean throughput; hollow = some seeds failed."""
    df = pd.read_csv(csv_path)
    densities = sorted(df["density"].unique())
    variants = sorted(
        df["planner"].unique(),
        key=lambda p: (
            not p.startswith("prioritized"),
            df.loc[df["planner"] == p, "throughput"].mean(),
        ),
    )
    size = (5.2 * len(densities), 0.42 * len(variants) + 1.6)
    fig, axes = plt.subplots(1, len(densities), figsize=size)
    axes = np.atleast_1d(axes)
    for ax, density in zip(axes, densities, strict=True):
        sub = df[df["density"] == density]
        for y, planner in enumerate(variants):
            rows = sub[sub["planner"] == planner]
            color = _style(planner)["color"]
            failed = rows["failed"].mean()
            ax.errorbar(rows["throughput"].mean(), y, xerr=rows["throughput"].std(), color=color,
                        marker="o", markersize=7, linewidth=1.2, capsize=2,
                        markerfacecolor="white" if failed > 0 else color)  # fmt: skip
        ax.set_yticks(range(len(variants)))
        ax.set_yticklabels(variants if ax is axes[0] else [], fontsize=8)
        n_robots = int(sub["n_robots"].iloc[0])
        _setup(ax, "Throughput (tasks per step)", "", f"density {density} ({n_robots} robots)")
        ax.invert_yaxis()
    note = "dot = mean over seeds, whisker = 1 standard deviation; hollow = a seed failed"
    fig.text(0.99, 0.01, note, ha="right", fontsize=8, color=INK2)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(out_png, dpi=150, facecolor="white")
    plt.close(fig)


_KINDS = {
    "density": plot_throughput_vs_density,
    "scaling": plot_scaling,
    "disturbance": plot_disturbance_damage,
    "replan": plot_replan_rules,
    "tuning": plot_tuning,
}


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Draw a chart from a results CSV.")
    parser.add_argument("kind", choices=sorted(_KINDS))
    parser.add_argument("csv")
    parser.add_argument("out_png")
    args = parser.parse_args(argv)
    _KINDS[args.kind](args.csv, args.out_png)


if __name__ == "__main__":
    main()
