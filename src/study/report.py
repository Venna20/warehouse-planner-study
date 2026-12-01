"""Turn a results CSV into a markdown table (GRAY), for notes and the decision memo.

    python -m study.report results/x.csv --index planner --columns density --value throughput
    python -m study.report results/x.csv --index planner --columns n_robots --value failed --pct
"""

import argparse
from pathlib import Path

import pandas as pd


def pivot(
    df: pd.DataFrame, index: str, columns: str, value: str, agg: str = "mean"
) -> pd.DataFrame:
    """Aggregate ``value`` for each (index, columns) pair; ``agg`` is mean, sum, min, max, std..."""
    return df.pivot_table(index=index, columns=columns, values=value, aggfunc=agg, sort=False)


def to_markdown(table: pd.DataFrame, digits: int = 3, pct: bool = False) -> str:
    """A GitHub-style markdown table. ``pct`` shows fractions as percentages."""

    def fmt(v: object) -> str:
        if v is None or (isinstance(v, float) and pd.isna(v)):
            return "-"
        if isinstance(v, int | float):
            return f"{100 * v:.0f}%" if pct else f"{v:.{digits}f}".rstrip("0").rstrip(".")
        return str(v)

    head = [str(table.index.name or "")] + [str(c) for c in table.columns]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for name, row in table.iterrows():
        lines.append("| " + " | ".join([str(name)] + [fmt(v) for v in row]) + " |")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Markdown table from a results CSV.")
    parser.add_argument("csv")
    parser.add_argument("--index", default="planner")
    parser.add_argument("--columns", default="density")
    parser.add_argument("--value", default="throughput")
    parser.add_argument("--agg", default="mean")
    parser.add_argument("--digits", type=int, default=3)
    parser.add_argument("--pct", action="store_true", help="show values as percentages")
    args = parser.parse_args(argv)
    df = pd.read_csv(Path(args.csv))
    table = pivot(df, args.index, args.columns, args.value, args.agg)
    print(to_markdown(table, args.digits, args.pct))


if __name__ == "__main__":
    main()
