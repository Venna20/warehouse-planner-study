import pandas as pd

from study.report import main, pivot, to_markdown


def sample():
    return pd.DataFrame(
        {
            "planner": ["a", "a", "b", "b"],
            "density": [0.1, 0.2, 0.1, 0.2],
            "throughput": [1.0, 2.0, 0.5, float("nan")],
            "failed": [False, True, False, False],
        }
    )


def test_pivot_and_markdown():
    table = pivot(sample(), "planner", "density", "throughput")
    md = to_markdown(table)
    assert md.splitlines()[0] == "| planner | 0.1 | 0.2 |"
    assert "| a | 1 | 2 |" in md and "| b | 0.5 | - |" in md


def test_percent_format_and_cli(tmp_path, capsys):
    csv = tmp_path / "r.csv"
    sample().to_csv(csv, index=False)
    main([str(csv), "--value", "failed", "--pct"])
    out = capsys.readouterr().out
    assert "| a | 0% | 100% |" in out
