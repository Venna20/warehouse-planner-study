"""Planner registry: look planners up by name so experiment files can say ``planners = [...]``.

To add a planner: write a class that follows ``study.interfaces.Planner``, decorate it with
``@register("my_name")``, and make sure its module is imported at the bottom of this file.
"""

from collections.abc import Callable
from typing import Any, TypeVar

from study.interfaces import Planner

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


def get_planner(name: str, **kwargs: Any) -> Planner:
    """A fresh planner instance. Raises ``KeyError`` listing valid names if unknown."""
    if name not in _REGISTRY:
        raise KeyError(f"unknown planner {name!r}; available: {list_planners()}")
    return _REGISTRY[name](**kwargs)


def list_planners() -> list[str]:
    return sorted(_REGISTRY)


from study.planners import sanity  # noqa: E402, F401  (importing registers the sanity planners)
