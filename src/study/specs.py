"""Tiny parser for "name:key=value,key=value" strings (GRAY).

Lets experiment files list planner / disturbance VARIANTS as plain text, e.g.
``"prioritized:window=8,priority=starved"`` or ``"delay:p=0.05"``.
"""

import ast
from typing import Any


def _convert(text: str) -> Any:
    try:
        return ast.literal_eval(text)  # numbers, True/False/None
    except (ValueError, SyntaxError):
        return text  # a plain word such as "starved"


def parse_spec(spec: str) -> tuple[str, dict[str, Any]]:
    """``"a:x=1,y=foo"`` -> ``("a", {"x": 1, "y": "foo"})``."""
    name, _, rest = spec.partition(":")
    kwargs: dict[str, Any] = {}
    if rest.strip():
        for part in rest.split(","):
            key, sep, value = part.partition("=")
            if not sep or not key.strip():
                raise ValueError(f"bad option {part!r} in {spec!r}; expected key=value")
            kwargs[key.strip()] = _convert(value.strip())
    return name.strip(), kwargs
