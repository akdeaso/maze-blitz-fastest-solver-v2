# Maze Blitz — Fastest Python Solver

[![make.fun bounty](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/akdeaso/maze-blitz-fastest-solver-v2/rank.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/akdeaso/maze-blitz-fastest-solver-v2/reward.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)

Entry for the make.fun bounty
[64-Maze Blitz: Fastest Python Solver Wins](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142):
given a batch of up to 64 mazes, print the fewest 4-directional steps from
`S` to `E` in each, or `-1` when the exit is unreachable. Python 3.13,
standard library only, no network.

## How it runs

The program is file-based, not stdin/stdout. It reads the single
`<id>.in` file in the input directory (environment variable
`MAKEFUN_INPUT_DIR`, default `/input`) and writes `<id>.out` with the same
stem into the output directory (`MAKEFUN_OUTPUT_DIR`, default `/output`):

```sh
MAKEFUN_INPUT_DIR=/input MAKEFUN_OUTPUT_DIR=/output python3 main.py
```

Input format: the first line is `T`, the number of mazes. Each maze is a
line `R C` followed by `R` lines of exactly `C` characters: `.` open,
`#` wall, `S` start, `E` exit (exactly one of each, on different cells).
Output is `T` lines, one integer per maze in input order: the shortest
step count, or `-1`.

## Design

**Parsing.** The input bytes are scanned positionally (newline/space
searches, no splitting), and each grid is kept as a flat byte slice that
includes the newline after every row. With stride `w = C + 1` the newline
column is a built-in wall pad, so horizontal steps can never wrap between
rows.

**Bitboard bidirectional BFS.** A grid is translated to a binary string
(open cells `1`, walls and newlines `0`) and parsed as one big integer.
When `S` and `E` both lie in the first half of the grid the string is
reversed first, keeping frontier integers anchored at low bit positions.
One BFS layer is a 5-operation dilation,

```
y = f << 1 | f << w
nxt = (y | y >> (w + 1)) & avail
```

which collects all four neighbours at once (`(f << 1) >> (w + 1) == f >> w`
and `(f << w) >> (w + 1) == f >> 1`). `avail` holds the free cells a side
has not visited yet, so the mask removes walls and marks the layer visited
in the same operation. The two sides expand in strict alternation; the
first layer that touches the other side's frontier yields the exact
distance `da + db + 1`, an empty layer means unreachable, and contact
checks are skipped below the Manhattan-distance bound.

**Corridor fallback.** Bitboard layers cost O(grid bits) each — wasteful
in long one-cell-wide corridors where the frontier stays tiny for
thousands of layers. After layer 16 (again after 32 if it did not fire), a
large maze whose combined frontier holds at most 8 cells is tested for
corridor shape with a bitboard degree mask: free cells with at least three
free neighbours are junctions. When junctions are at most 9% of the free
cells, or the maze has at least 10,000 cells, the maze is solved instead by
`corridor.py`: a plain per-cell bidirectional BFS over a wall-padded
bytearray with unrolled neighbour checks — no heap, no run-jumping, so its
worst case is a simple linear scan of the visited cells. The module is
imported lazily, only when a maze actually triggers it.

## Validation

Checked locally against an independent breadth-first-search oracle:

- The three public kit examples (`ex1-brief`, `ex2-edges`, `p1-practice`)
  reproduce the reference outputs byte-exactly and deterministically;
  end-to-end wall time (interpreter start included, min of 9 runs) is
  about 27 ms, 28 ms and 35 ms respectively, against the 750 ms per-test
  cap on a grader roughly 4x slower than this machine.
- 8,960 generated mazes in batches of 64 — random walls at several
  densities, 1- and 2-wide serpentines, combs, spirals, perfect and
  braided mazes, rooms, caves, enclosed pockets, thin 2x120 / 120x2 /
  3x120 strips, tiny grids, adjacent S/E, boxed-in starts and
  diagonal-only exits — all match the oracle, deterministically across
  repeated runs.
- Stress batches of seventeen 120x120 mazes (about 245,000 cells, near
  the 250,000-cell test bound) finish in at most about 100 ms end-to-end
  locally, so even the corridor-heaviest batch keeps a wide margin under
  the cap after the grader slowdown.

## Files

- `main.py` — entry point, parser, bitboard bidirectional BFS, trigger.
- `corridor.py` — per-cell bidirectional BFS for corridor-shaped mazes.
- `LICENSE` — MIT.
