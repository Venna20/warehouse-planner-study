"""PURPLE STUB: replan rules (milestone M6). Only the interface is declared; nothing is built.

What it is (beginner terms): when something unexpected happens (a cell gets blocked, a robot
breaks down), a planner may need to recompute routes. A *replan rule* decides WHO to
recompute and WHEN, so we can compare cheap rules against expensive ones.

The idea in a few lines:
  - Replan everyone: best quality, most compute.
  - Replan affected robots only: those whose planned route touches the problem.
  - Local repair: nearby robots just wait or sidestep.
  - Periodic window: replan every k steps for the next W steps.
  - Event-triggered: replan only when something drifts past a threshold.

First version should: implement "replan everyone" and "replan affected only" behind the
``ReplanRule`` protocol and let planners accept one.

Tests that will prove it works: with no disturbance every rule gives the same result; with a
blocked cell the "affected only" rule replans fewer robots than "everyone" yet stays
collision-free.
"""

from study.interfaces import ALL, ReplanRule

__all__ = ["ALL", "ReplanRule"]
