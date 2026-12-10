"""Exact cell traversal for segments joining grid-cell centers."""

from core.grid_map import GridMap
from core.interfaces import Cell


def line_of_sight(grid: GridMap, a: Cell, b: Cell) -> bool:
    """Reject any occupied cell touched by the segment, including corner contacts."""
    if not grid.free(a) or not grid.free(b):
        return False
    row, col = map(int, a)
    b = int(b[0]), int(b[1])
    rows, cols = abs(b[0] - row), abs(b[1] - col)
    dr, dc = (1 if b[0] > row else -1), (1 if b[1] > col else -1)
    crossed_rows = crossed_cols = 0
    while (row, col) != b:
        row_time = (2 * crossed_rows + 1) * cols
        col_time = (2 * crossed_cols + 1) * rows
        advance_row = crossed_rows < rows and (crossed_cols == cols or row_time <= col_time)
        advance_col = crossed_cols < cols and (crossed_rows == rows or col_time <= row_time)
        if advance_row and advance_col:
            if not grid.free((row + dr, col)) or not grid.free((row, col + dc)):
                return False
        if advance_row:
            row += dr
            crossed_rows += 1
        if advance_col:
            col += dc
            crossed_cols += 1
        if not grid.free((row, col)):
            return False
    return True
