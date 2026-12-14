"""64-Maze Blitz solver: slim bitboard bidirectional BFS.

One file, standard library only. The hot path is a layer-synchronous
bidirectional BFS over Python big integers: each maze becomes one
integer whose bits are the open cells (newline padding acts as a wall
column), and one BFS layer is five integer operations. Mazes whose
frontier stays narrow (corridors) hand over to a per-cell bidirectional
BFS that is only compiled when first needed.
"""
import os

# Bytes translation table: open cells become '1', everything else '0',
# so int(translated, 2) is the open-cell bitboard.
_TABLE = bytearray(b"0" * 256)
for _ch in b".SE":
    _TABLE[_ch] = 49  # ord('1')
_TABLE = bytes(_TABLE)

# State table for the corridor engine: open cells become 1, else 0.
_STATE = bytearray(256)
for _ch in b".SE":
    _STATE[_ch] = 1
_STATE = bytes(_STATE)

# Per-cell corridor engine, compiled lazily via exec on first use so
# ordinary batches never pay its compile time. It restarts the search
# from S and E on a padded grid. Two visited bytearrays keep both
# sides' balls exact (a cell may be visited by both sides), and
# contact is tested against the other side's current frontier, so
# da + db is the true shortest distance.
_CORRIDOR = """
def solve_cells(grid, w, s, e):
    pad = bytes(w)
    st = pad + grid.translate(_STATE) + pad
    s += w
    e += w
    va = bytearray(len(st))
    vb = bytearray(len(st))
    va[s] = 1
    vb[e] = 1
    fa = [s]
    fb = [e]
    da = db = 0
    while fa and fb:
        da += 1
        fb_set = set(fb)
        nxt = []
        append = nxt.append
        for p in fa:
            q = p - 1
            if st[q] and not va[q]:
                if q in fb_set:
                    return da + db
                va[q] = 1
                append(q)
            q = p + 1
            if st[q] and not va[q]:
                if q in fb_set:
                    return da + db
                va[q] = 1
                append(q)
            q = p - w
            if st[q] and not va[q]:
                if q in fb_set:
                    return da + db
                va[q] = 1
                append(q)
            q = p + w
            if st[q] and not va[q]:
                if q in fb_set:
                    return da + db
                va[q] = 1
                append(q)
        fa = nxt
        if not fa:
            return -1
        db += 1
        fa_set = set(fa)
        nxt = []
        append = nxt.append
        for p in fb:
            q = p - 1
            if st[q] and not vb[q]:
                if q in fa_set:
                    return da + db
                vb[q] = 1
                append(q)
            q = p + 1
            if st[q] and not vb[q]:
                if q in fa_set:
                    return da + db
                vb[q] = 1
                append(q)
            q = p - w
            if st[q] and not vb[q]:
                if q in fa_set:
                    return da + db
                vb[q] = 1
                append(q)
            q = p + w
            if st[q] and not vb[q]:
                if q in fa_set:
                    return da + db
                vb[q] = 1
                append(q)
        fb = nxt
    return -1
"""

_solve_cells = None


def solve_one(rows, r, c):
    """Shortest S->E steps in one maze given as a list of row bytes."""
    global _solve_cells
    grid = b"\n".join(rows)
    w = c + 1
    size = len(grid)
    s = grid.find(b"S")
    e = grid.find(b"E")
    # Rotate 180 degrees when S and E sit in the first half, so both
    # frontiers start at the low end of the big integers and the
    # integer operands stay small while the search is young.
    if s + e < size:
        grid = grid[::-1]
        s = size - 1 - s
        e = size - 1 - e
    sr, sc = divmod(s, w)
    er, ec = divmod(e, w)
    manh = abs(sr - er) + abs(sc - ec)
    open_bits = int(grid.translate(_TABLE), 2)
    fa = 1 << (size - 1 - s)
    fb = 1 << (size - 1 - e)
    av_a = open_bits ^ fa
    av_b = open_bits ^ fb
    da = db = 0
    while True:
        # Expand side A one layer: the 5-op dilation
        # y = f<<1 | f<<w; (y | y>>(w+1)) & avail reaches all four
        # neighbours, because (f<<1)>>(w+1) == f>>w and
        # (f<<w)>>(w+1) == f>>1. The pad column absorbs row wraps.
        y = fa << 1 | fa << w
        na = (y | y >> (w + 1)) & av_a
        da += 1
        if da + db >= manh and na & fb:
            return da + db
        if not na:
            return -1
        av_a ^= na
        fa = na
        # Narrow frontier on a large maze means corridors: the
        # per-cell engine walks them without big-integer layers.
        if da == 48 and size > 2000 and fa.bit_count() + fb.bit_count() <= 8:
            if _solve_cells is None:
                namespace = {"_STATE": _STATE}
                exec(_CORRIDOR, namespace)
                _solve_cells = namespace["solve_cells"]
            return _solve_cells(grid, w, s, e)
        y = fb << 1 | fb << w
        nb = (y | y >> (w + 1)) & av_b
        db += 1
        if da + db >= manh and nb & fa:
            return da + db
        if not nb:
            return -1
        av_b ^= nb
        fb = nb


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = [n for n in os.listdir(in_dir) if n.endswith(".in")][0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        tokens = fh.read().split()
    answers = []
    i = 1
    for _ in range(int(tokens[0])):
        r = int(tokens[i])
        c = int(tokens[i + 1])
        i += 2
        answers.append(str(solve_one(tokens[i:i + r], r, c)))
        i += r
    out_name = name[:-3] + ".out"
    with open(os.path.join(out_dir, out_name), "w") as fh:
        fh.write("\n".join(answers) + "\n")


if __name__ == "__main__":
    main()
