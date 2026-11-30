"""The warehouse floor as a grid of free cells and walls (GRAY)."""

from collections import deque
from collections.abc import Iterable, Sequence

from study.types import MOVES, Cell, step_cell


class Grid:
    """A rectangular map. ``walls`` are cells robots can never enter (shelves, obstacles)."""

    def __init__(self, width: int, height: int, walls: Iterable[Cell] = ()) -> None:
        if width < 1 or height < 1:
            raise ValueError(f"grid must be at least 1x1, got {width}x{height}")
        self.width = width
        self.height = height
        self.walls: frozenset[Cell] = frozenset(walls)
        for x, y in self.walls:
            if not (0 <= x < width and 0 <= y < height):
                raise ValueError(f"wall {(x, y)} is outside the {width}x{height} grid")
        # Sorted so that "the i-th free cell" is the same on every machine and every run.
        self.free_cells: list[Cell] = [
            (x, y) for x in range(width) for y in range(height) if (x, y) not in self.walls
        ]
        self._free_set = frozenset(self.free_cells)
        self._index = {c: i for i, c in enumerate(self.free_cells)}
        self._neighbor_cache: dict[Cell, tuple[Cell, ...]] = {}

    @classmethod
    def from_ascii(cls, rows: Sequence[str]) -> "Grid":
        """Build a grid from text rows: ``#`` is a wall, ``.`` is a free cell."""
        if not rows:
            raise ValueError("need at least one row")
        width = len(rows[0])
        walls: list[Cell] = []
        for y, row in enumerate(rows):
            if len(row) != width:
                raise ValueError(f"row {y} has length {len(row)}, expected {width}")
            for x, ch in enumerate(row):
                if ch == "#":
                    walls.append((x, y))
                elif ch != ".":
                    raise ValueError(f"unknown map character {ch!r} at {(x, y)}")
        return cls(width, len(rows), walls)

    def to_ascii(self) -> list[str]:
        return [
            "".join("#" if (x, y) in self.walls else "." for x in range(self.width))
            for y in range(self.height)
        ]

    @property
    def n_free(self) -> int:
        return len(self.free_cells)

    def in_bounds(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.height

    def passable(self, cell: Cell) -> bool:
        """True if the cell is inside the map and not a wall."""
        return cell in self._free_set

    def index_of(self, cell: Cell) -> int:
        """Position of a free cell in ``free_cells`` (used for uniform sampling)."""
        return self._index[cell]

    def neighbors(self, cell: Cell) -> tuple[Cell, ...]:
        """Free 4-neighbors of ``cell`` (not including the cell itself)."""
        cached = self._neighbor_cache.get(cell)
        if cached is None:
            cached = tuple(
                n for n in (step_cell(cell, m) for m in MOVES) if n in self._free_set
            )
            self._neighbor_cache[cell] = cached
        return cached

    def is_connected(self) -> bool:
        """True if every free cell can reach every other free cell. Empty maps are not."""
        if not self.free_cells:
            return False
        start = self.free_cells[0]
        seen = {start}
        queue = deque([start])
        while queue:
            for n in self.neighbors(queue.popleft()):
                if n not in seen:
                    seen.add(n)
                    queue.append(n)
        return len(seen) == self.n_free

    def __repr__(self) -> str:
        return f"Grid({self.width}x{self.height}, n_free={self.n_free})"
