"""Charts from a results CSV (GRAY)."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")  # draw to files only, so it works with no screen
import matplotlib.pyplot as plt  # noqa: E402
import pandas as pd  # noqa: E402

# Color-blind-safe colors AND distinct line styles/markers so it reads in grayscale.
_COLORS = ["#0072B2", "#D55E00", "#009E73", "#CC79A7", "#E69F00", "#56B4E9"]
_STYLES = ["-", "--", "-.", ":", (0, (5, 1)), (0, (3, 1, 1, 1))]
_MARKERS = ["o", "s", "^", "D", "v", "P"]


def plot_throughput_vs_density(csv_path: str | Path, out_png: str | Path) -> None:
    """Left: mean throughput vs density (band = min to max over seeds).
    Right: mean planning time per step vs density."""
    df = pd.read_csv(csv_path)
    fig, (ax_tp, ax_ms) = plt.subplots(1, 2, figsize=(11, 4.2))

    for k, (planner, sub) in enumerate(df.groupby("planner", sort=True)):
        style = dict(
            color=_COLORS[k % len(_COLORS)],
            linestyle=_STYLES[k % len(_STYLES)],
            marker=_MARKERS[k % len(_MARKERS)],
            label=planner,
        )
        tp = sub.groupby("density")["throughput"].agg(["mean", "min", "max"])
        ax_tp.plot(tp.index, tp["mean"], **style)
        ax_tp.fill_between(tp.index, tp["min"], tp["max"], color=style["color"], alpha=0.15)
        ms = sub.groupby("density")["planning_ms_mean"].mean()
        ax_ms.plot(ms.index, ms.values, **style)

    ax_tp.set_xlabel("Density (robots / free cells)")
    ax_tp.set_ylabel("Throughput (tasks completed per step)")
    ax_tp.set_title("Throughput vs density")
    ax_tp.text(
        0.01, 0.01, "line = mean over seeds; band = min to max", transform=ax_tp.transAxes,
        fontsize=8, color="#555555",
    )
    ax_ms.set_xlabel("Density (robots / free cells)")
    ax_ms.set_ylabel("Mean planning time per step (ms)")
    ax_ms.set_title("Planner compute time")
    for ax in (ax_tp, ax_ms):
        ax.grid(alpha=0.3)
        ax.set_xlim(left=0)
        top = ax.get_ylim()[1]
        ax.set_ylim(-0.04 * top, top)  # a little room so lines at zero stay visible
    ax_tp.legend(title="planner")
    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Plot throughput vs density from a results CSV.")
    parser.add_argument("csv")
    parser.add_argument("out_png")
    args = parser.parse_args(argv)
    plot_throughput_vs_density(args.csv, args.out_png)


if __name__ == "__main__":
    main()
