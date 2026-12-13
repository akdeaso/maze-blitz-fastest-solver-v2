"""Per-cell bidirectional BFS for corridor-shaped mazes.

``main.py`` hands a maze here when the bitboard frontier stays tiny deep
into the search and the grid is mostly one-cell-wide corridors: there the
bitboard pays O(grid bits) per layer for thousands of layers, while a plain
per-cell search only ever touches the cells it visits.

The grid arrives as the flat byte slice from the input (rows of ``C``
characters each followed by a newline, stride ``width = C + 1``).  It is
copied into a bytearray with an extra wall row above and below, so neighbour
offsets ``-1``, ``+1``, ``-width`` and ``+width`` are always in bounds; the
newline column and the pad rows act as walls, which also stops steps from
wrapping between rows.

Cell marks in the buffer:

- ``'.'`` free and unvisited
- ``'A'`` / ``'B'`` current frontier of side A (from S) / side B (from E)
- ``'a'`` / ``'b'`` visited by that side in an earlier layer
- ``'#'`` / ``'\\n'`` wall

The sides expand in strict alternation, A then B, one full layer each, the
same discipline as the bitboard search: the first expansion that steps onto
the other side's current frontier gives the exact distance
``dist_a + dist_b + 1``, and an empty layer means unreachable.  A cell is
demoted from frontier mark to visited mark when its own layer is expanded,
so frontier contact is never confused with old visited cells.  No heap, no
run-jumping: every step is a single cell, which keeps the worst case a
simple linear scan of the visited cells.
"""


def solve_cells(grid, width):
    """Shortest S->E distance in ``grid`` (stride ``width``), or -1."""
    pad = b"#" * width
    buf = bytearray(pad + grid + pad)
    start = grid.find(83) + width  # 'S', shifted past the top pad row
    goal = grid.find(69) + width  # 'E'
    buf[start] = 65  # 'A'
    buf[goal] = 66  # 'B'

    front_a = [start]
    front_b = [goal]
    dist_a = 0
    dist_b = 0
    w = width

    while True:
        # --- expand side A by one layer ---
        nxt = []
        append = nxt.append
        for p in front_a:
            buf[p] = 97  # demote 'A' -> 'a' (visited)
            q = p - 1
            c = buf[q]
            if c == 46:  # '.'
                buf[q] = 65
                append(q)
            elif c == 66:  # 'B' frontier: contact
                return dist_a + dist_b + 1
            q = p + 1
            c = buf[q]
            if c == 46:
                buf[q] = 65
                append(q)
            elif c == 66:
                return dist_a + dist_b + 1
            q = p - w
            c = buf[q]
            if c == 46:
                buf[q] = 65
                append(q)
            elif c == 66:
                return dist_a + dist_b + 1
            q = p + w
            c = buf[q]
            if c == 46:
                buf[q] = 65
                append(q)
            elif c == 66:
                return dist_a + dist_b + 1
        if not nxt:
            return -1
        front_a = nxt
        dist_a += 1

        # --- expand side B by one layer ---
        nxt = []
        append = nxt.append
        for p in front_b:
            buf[p] = 98  # demote 'B' -> 'b' (visited)
            q = p - 1
            c = buf[q]
            if c == 46:  # '.'
                buf[q] = 66
                append(q)
            elif c == 65:  # 'A' frontier: contact
                return dist_a + dist_b + 1
            q = p + 1
            c = buf[q]
            if c == 46:
                buf[q] = 66
                append(q)
            elif c == 65:
                return dist_a + dist_b + 1
            q = p - w
            c = buf[q]
            if c == 46:
                buf[q] = 66
                append(q)
            elif c == 65:
                return dist_a + dist_b + 1
            q = p + w
            c = buf[q]
            if c == 46:
                buf[q] = 66
                append(q)
            elif c == 65:
                return dist_a + dist_b + 1
        if not nxt:
            return -1
        front_b = nxt
        dist_b += 1
