"""64-Maze Blitz solver: single-file bitboard bidirectional BFS.

Reads the single ``<id>.in`` batch from the input directory (env
``MAKEFUN_INPUT_DIR``, default ``/input``) and writes one answer per maze to
``<id>.out`` in the output directory (env ``MAKEFUN_OUTPUT_DIR``, default
``/output``).  Standard library only (``os``), no network, no local modules:
everything lives in this one file.

Design
------
Each maze grid is kept as a flat byte slice including the newline at the end
of every row, so the row stride is ``w = C + 1`` and the newline column acts
as a built-in wall pad: a step left from column 0 or right from column
``C - 1`` lands on a newline cell, never on the neighbouring row.

The grid is translated to a binary string (open cells ``1``, walls and
newlines ``0``) and parsed as one big integer in natural orientation:
original position ``p`` becomes bit ``size - 1 - p``.  A whole BFS layer is
then a handful of bigint shifts: with frontier ``f`` the dilation

    y = f << 1 | f << w
    nxt = (y | y >> (w + 1)) & avail

collects all four neighbours, because ``(f << 1) >> (w + 1) == f >> w`` and
``(f << w) >> (w + 1) == f >> 1``.  ``avail`` is the set of free cells this
side has not visited yet, so masking with it both removes walls and marks
the new layer visited in one operation.

The two sides expand in strict alternation, A then B, one full layer each.
Every freshly expanded layer is checked against the other side's current
frontier; the first contact yields the exact shortest distance
``da + db + 1``, and an empty layer means the exit is unreachable.

Corridor fallback: bitboard layers cost O(grid bits) each, which is wasteful
for long one-cell-wide corridors where the frontier stays tiny for thousands
of layers.  After layer 16 (and again after layer 32 if it did not fire),
a large maze whose combined frontier holds at most 8 cells is tested for
corridor shape with a bitboard degree mask: free cells with at least three
free neighbours are junctions, and when junctions make up at most 9% of the
free cells -- or the maze is at least 10,000 cells, where per-cell search is
bounded and safe -- the maze is handed to ``solve_cells`` below, a plain
per-cell bidirectional BFS in this same file.  No heap, no run-jumping, so
its worst case is a simple linear scan of the visited cells.
"""

import os

# '.' 'S' 'E' -> '1' (open), '#' and '\n' -> '0' (wall / row pad).
_TO_BITS = bytes.maketrans(b".SE#\n", b"11100")


def solve_cells(grid, w):
    """Per-cell bidirectional BFS over a wall-padded bytearray.

    ``grid`` is the flat row slice (stride ``w``, newline pad column).
    One padded copy is marked in place: ``A``/``C`` are side A's frontier
    (``C`` where the cell was already visited by B), ``B``/``D`` side B's,
    ``a``/``b`` visited by one side only, ``x`` visited by both, ``.``
    untouched.  Keeping both sides' visited marks makes this exactly the
    bitboard search done cell by cell: a side may enter cells the other
    side visited earlier, contact with the other side's *frontier* is the
    meeting point, and each side's visited set only grows, so the search
    always terminates.  Sides expand in strict alternation, one full
    frontier layer each; first frontier contact returns ``da + db + 1``
    and an empty layer returns -1.
    """
    buf = bytearray(b"#" * w)
    buf += grid
    buf += b"#" * w
    start = buf.find(83)  # 'S'
    goal = buf.find(69)  # 'E'
    buf[start] = 65  # 'A'
    buf[goal] = 66  # 'B'
    front_a = [start]
    front_b = [goal]
    dist_a = 0
    dist_b = 0

    while True:
        # --- expand side A by one layer ---
        for p in front_a:
            buf[p] = 120 if buf[p] == 67 else 97  # 'C'->'x', 'A'->'a'
        nxt = []
        append = nxt.append
        for p in front_a:
            q = p - 1
            c = buf[q]
            if c == 46:  # '.'
                buf[q] = 65
                append(q)
            elif c == 98:  # 'b'
                buf[q] = 67
                append(q)
            elif c == 66 or c == 68:  # 'B' / 'D': contact
                return dist_a + dist_b + 1
            q = p + 1
            c = buf[q]
            if c == 46:
                buf[q] = 65
                append(q)
            elif c == 98:
                buf[q] = 67
                append(q)
            elif c == 66 or c == 68:
                return dist_a + dist_b + 1
            q = p - w
            c = buf[q]
            if c == 46:
                buf[q] = 65
                append(q)
            elif c == 98:
                buf[q] = 67
                append(q)
            elif c == 66 or c == 68:
                return dist_a + dist_b + 1
            q = p + w
            c = buf[q]
            if c == 46:
                buf[q] = 65
                append(q)
            elif c == 98:
                buf[q] = 67
                append(q)
            elif c == 66 or c == 68:
                return dist_a + dist_b + 1
        if not nxt:
            return -1
        front_a = nxt
        dist_a += 1

        # --- expand side B by one layer ---
        for p in front_b:
            buf[p] = 120 if buf[p] == 68 else 98  # 'D'->'x', 'B'->'b'
        nxt = []
        append = nxt.append
        for p in front_b:
            q = p - 1
            c = buf[q]
            if c == 46:  # '.'
                buf[q] = 66
                append(q)
            elif c == 97:  # 'a'
                buf[q] = 68
                append(q)
            elif c == 65 or c == 67:  # 'A' / 'C': contact
                return dist_a + dist_b + 1
            q = p + 1
            c = buf[q]
            if c == 46:
                buf[q] = 66
                append(q)
            elif c == 97:
                buf[q] = 68
                append(q)
            elif c == 65 or c == 67:
                return dist_a + dist_b + 1
            q = p - w
            c = buf[q]
            if c == 46:
                buf[q] = 66
                append(q)
            elif c == 97:
                buf[q] = 68
                append(q)
            elif c == 65 or c == 67:
                return dist_a + dist_b + 1
            q = p + w
            c = buf[q]
            if c == 46:
                buf[q] = 66
                append(q)
            elif c == 97:
                buf[q] = 68
                append(q)
            elif c == 65 or c == 67:
                return dist_a + dist_b + 1
        if not nxt:
            return -1
        front_b = nxt
        dist_b += 1


def solve_maze(grid, rows, cols):
    """Shortest 4-directional S->E distance in one maze, or -1."""
    w = cols + 1
    size = len(grid)
    s_pos = grid.find(83)  # 'S'
    e_pos = grid.find(69)  # 'E'
    free = int(grid.translate(_TO_BITS), 2)
    front_a = 1 << (size - 1 - s_pos)
    front_b = 1 << (size - 1 - e_pos)
    avail_a = free ^ front_a
    avail_b = free ^ front_b
    dist_a = 0
    dist_b = 0

    while True:
        # --- expand side A by one layer ---
        y = front_a << 1 | front_a << w
        nxt = (y | y >> (w + 1)) & avail_a
        if not nxt:
            return -1
        if nxt & front_b:
            return dist_a + dist_b + 1
        avail_a -= nxt
        front_a = nxt
        dist_a += 1

        # --- corridor trigger, checked after layers 16 and 32 ---
        if dist_a == 16 or dist_a == 32:
            # Short-circuit: when side A's frontier alone already exceeds
            # 8 cells (the common open-maze case), skip counting side B's
            # frontier bit_count entirely.
            if size > 2000 and (fa := front_a.bit_count()) <= 8 and fa + front_b.bit_count() <= 8:
                if rows * cols >= 10000:
                    # Large maze: per-cell search is bounded and safe, so
                    # skip the junction test entirely.
                    return solve_cells(grid, w)
                # Junction mask: free cells with >= 3 free neighbours.
                m_left = free << 1 & free
                m_right = free >> 1 & free
                m_down = free << w & free
                m_up = free >> w & free
                junctions = (m_left & m_right & (m_down | m_up)) | (
                    m_down & m_up & (m_left | m_right)
                )
                if junctions.bit_count() * 100 <= free.bit_count() * 9:
                    return solve_cells(grid, w)

        # --- expand side B by one layer ---
        y = front_b << 1 | front_b << w
        nxt = (y | y >> (w + 1)) & avail_b
        if not nxt:
            return -1
        if nxt & front_a:
            return dist_a + dist_b + 1
        avail_b -= nxt
        front_b = nxt
        dist_b += 1


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")

    name = None
    for entry in os.listdir(in_dir):
        if entry.endswith(".in"):
            name = entry
            break
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()

    # Fast positional parse: the format is strict (LF lines, one space in
    # the "R C" header, no blank lines), so newline/space scans suffice.
    nl = data.find(10)
    total = int(data[:nl])
    pos = nl + 1

    answers = []
    append = answers.append
    for _ in range(total):
        sp = data.find(32, pos)
        rows = int(data[pos:sp])
        nl = data.find(10, sp)
        cols = int(data[sp + 1 : nl])
        start = nl + 1
        end = start + rows * (cols + 1)
        append(str(solve_maze(data[start:end], rows, cols)))
        pos = end

    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, name[:-3] + ".out"), "w") as fh:
        fh.write("\n".join(answers) + "\n")


if __name__ == "__main__":
    main()
