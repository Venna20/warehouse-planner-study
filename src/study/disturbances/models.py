"""ORANGE STUB: real disturbances (milestone M5). Nothing is implemented yet.

What they are (beginner terms): things that go wrong in a real warehouse. We add them one at
a time and dial them up to see how much each one hurts a planner.

Planned disturbances (see docs/PROJECT_CONTEXT.md section 10):
  - Delays: each step a robot fails to move with probability p.
  - Breakdown: a robot stops for T steps, or forever.
  - Blocked cell: a cell is closed for a period (spill, person).
  - Hot spots and surges: skewed goal distribution (plugs into ``tasks.GoalDistribution``).
Later, if time allows: station queues, battery charging, turning and acceleration.

Each one will follow ``study.interfaces.Disturbance`` (``reset`` and ``effects``) and register
itself with ``register_disturbance``. All randomness must come from the ``rng`` passed in.

Tests that will prove it works: with intensity 0 results match ``NoDisturbance`` exactly;
stalled robots never move; blocked cells are never entered; same seed gives same effects.
"""
