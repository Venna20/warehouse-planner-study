"""Map builders: open floor, warehouse with shelf blocks, and MovingAI benchmark files (GRAY)."""

from pathlib import Path

from study.grid import Grid
from study.types import Cell


def open_map(width: int, height: int) -> Grid:
    """An empty room with no walls."""
    return Grid(width, height)


def warehouse_map(
    width: int = 33,
    height: int = 21,
    block_w: int = 7,
    block_h: int = 3,
    aisle_w: int = 1,
) -> Grid:
    """Shelf blocks (walls) separated by aisles, with a free aisle around the border.

    Robots must travel through the shared aisles, which is what makes traffic jams happen.
    Blocks are laid out left-to-right and top-to-bottom while a whole block still fits inside
    the border. The defaults tile a 33x21 map exactly (4 x 5 blocks).
    """
    if min(block_w, block_h, aisle_w) < 1:
        raise ValueError("block_w, block_h and aisle_w must all be at least 1")
    walls: set[Cell] = set()
    y = aisle_w
    while y + block_h <= height - aisle_w:
        x = aisle_w
        while x + block_w <= width - aisle_w:
            walls.update((bx, by) for bx in range(x, x + block_w) for by in range(y, y + block_h))
            x += block_w + aisle_w
        y += block_h + aisle_w
    grid = Grid(width, height, walls)
    if grid.n_free == 0:
        raise ValueError("warehouse parameters leave no free space")
    if not grid.is_connected():
        raise ValueError(
            f"warehouse parameters (width={width}, height={height}, block_w={block_w}, "
            f"block_h={block_h}, aisle_w={aisle_w}) produce a disconnected map"
        )
    return grid


# MovingAI .map format: 'G' and 'S' are passable ground/swamp; '.' is ground.
_PASSABLE = set(".GS")
_OBSTACLE = set("@OTW")


def load_movingai_map(path: str | Path) -> Grid:
    """Parse a MovingAI ``.map`` file.

    Format: header lines ``type octile``, ``height N``, ``width N``, ``map``; then N rows.
    ``. G S`` are passable; ``@ O T W`` are obstacles (see https://movingai.com/benchmarks/).
    """
    lines = Path(path).read_text().splitlines()
    height = width = None
    body_start = None
    for i, line in enumerate(lines):
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "height":
            height = int(parts[1])
        elif parts[0] == "width":
            width = int(parts[1])
        elif parts[0] == "map":
            body_start = i + 1
            break
    if height is None or width is None or body_start is None:
        raise ValueError(f"{path}: missing height/width/map header lines")
    rows = [r.rstrip("\r\n") for r in lines[body_start : body_start + height]]
    if len(rows) != height:
        raise ValueError(f"{path}: expected {height} map rows, found {len(rows)}")
    walls: list[Cell] = []
    for y, row in enumerate(rows):
        if len(row) != width:
            raise ValueError(f"{path}: row {y} has length {len(row)}, expected {width}")
        for x, ch in enumerate(row):
            if ch in _OBSTACLE:
                walls.append((x, y))
            elif ch not in _PASSABLE:
                raise ValueError(f"{path}: unknown map character {ch!r} at {(x, y)}")
    return Grid(width, height, walls)


def density_to_n_robots(grid: Grid, density: float) -> int:
    """Robots = density x free cells, rounded, kept between 1 and ``n_free``."""
    return max(1, min(grid.n_free, round(density * grid.n_free)))
