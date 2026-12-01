"""Planner registry: look planners up by name so experiment files can say ``planners = [...]``.

To add a planner: write a class that follows ``study.interfaces.Planner``, decorate it with
``@register("my_name")``, and make sure its module is imported at the bottom of this file.
"""

from collections.abc import Callable
from typing import Any, TypeVar

from study.interfaces import Planner
from study.specs import parse_spec

T = TypeVar("T")
_REGISTRY: dict[str, Callable[..., Planner]] = {}


def register(name: str) -> Callable[[type[T]], type[T]]:
    """Class decorator that records the class under ``name``."""

    def decorator(cls: type[T]) -> type[T]:
        if name in _REGISTRY:
            raise ValueError(f"planner {name!r} is already registered")
        _REGISTRY[name] = cls  # type: ignore[assignment]
        return cls

    return decorator


# Short names for the settings chosen by tuning (see docs/DECISIONS.md and experiments/m4_*).
ALIASES: dict[str, str] = {
    "prioritized_tuned": "prioritized:scope=all,priority=starved,max_retries=30",
    "pibt_tuned": "pibt:tiebreak=distance",
    "pibt_robust": "pibt:tiebreak=distance,stall_memory=5",  # detours around long-broken robots
}


def get_planner(spec: str, **kwargs: Any) -> Planner:
    """A fresh planner. ``spec`` is a name, optionally with options: ``"prioritized:window=8"``.

    Aliases such as ``"prioritized_tuned"`` expand to their tuned options first; extra options
    (``"prioritized_tuned:budget_ms=1000"``) override them. Raises ``KeyError`` if unknown.
    """
    name, options = parse_spec(spec)
    if name in ALIASES:
        base_name, base_options = parse_spec(ALIASES[name])
        name, options = base_name, {**base_options, **options}
    if name not in _REGISTRY:
        raise KeyError(f"unknown planner {name!r}; available: {list_planners()}")
    return _REGISTRY[name](**{**options, **kwargs})


def list_planners() -> list[str]:
    return sorted(_REGISTRY)


def list_aliases() -> dict[str, str]:
    return dict(ALIASES)


from study.planners import pibt, prioritized, sanity  # noqa: E402, F401  (importing registers them)
