"""Disturbance registry plus the default "nothing goes wrong" disturbance (GRAY).

Real disturbances (ORANGE) live in ``models.py`` and are not built yet.
"""

from collections.abc import Callable, Sequence
from typing import Any, TypeVar

import numpy as np

from study.interfaces import Disturbance, Effects
from study.scenario import Scenario
from study.specs import parse_spec
from study.types import Cell

T = TypeVar("T")
_REGISTRY: dict[str, Callable[..., Disturbance]] = {}


def register_disturbance(name: str) -> Callable[[type[T]], type[T]]:
    def decorator(cls: type[T]) -> type[T]:
        if name in _REGISTRY:
            raise ValueError(f"disturbance {name!r} is already registered")
        _REGISTRY[name] = cls  # type: ignore[assignment]
        return cls

    return decorator


def get_disturbance(spec: str, **kwargs: Any) -> Disturbance:
    """A fresh disturbance. ``spec`` may carry options: ``"delay:p=0.05"``."""
    name, options = parse_spec(spec)
    if name not in _REGISTRY:
        raise KeyError(f"unknown disturbance {name!r}; available: {list_disturbances()}")
    return _REGISTRY[name](**{**options, **kwargs})


def list_disturbances() -> list[str]:
    return sorted(_REGISTRY)


@register_disturbance("none")
class NoDisturbance:
    """The calm baseline: nothing is blocked and no robot is stalled."""

    def reset(self, scenario: Scenario) -> None:
        pass

    def effects(self, t: int, positions: Sequence[Cell], rng: np.random.Generator) -> Effects:
        return Effects()


from study.disturbances import models  # noqa: E402, F401  (importing registers them)
