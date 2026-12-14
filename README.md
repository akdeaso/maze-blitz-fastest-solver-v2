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

**Parsing.** The input is split into whitespace-separated tokens at C
speed; each maze's rows are joined with newlines into one flat byte
string. With stride `w = C + 1` the newline column is a built-in wall
pad, so horizontal steps can never wrap between rows. When `S` and `E`
both sit in the first half of the grid, the grid is rotated 180 degrees
(a byte reversal) so both frontiers start at the low end of the big
integers and the integer operands stay small while the search is young.

**Bitboard bidirectional BFS.** A grid is translated to a binary string
(open cells `1`, walls and newlines `0`) and parsed as one big integer:
position `p` becomes bit `size - 1 - p`. One BFS layer is a
5-operation dilation,

```
y = f << 1 | f << w
nxt = (y | y >> (w + 1)) & avail
```

which collects all four neighbours at once (`(f << 1) >> (w + 1) == f >> w`
and `(f << w) >> (w + 1) == f >> 1`). Each side keeps an `avail` integer
of free cells it has not visited; the mask removes walls, and
`avail ^= layer` marks the layer visited without a per-layer inversion.
The two sides expand in strict alternation; a fresh layer is checked
against the other side's frontier once the Manhattan lower bound allows
contact, the first contact yields the exact distance `da + db`, and an
empty layer means unreachable.

**Corridor fallback.** Bitboard layers cost O(grid bits) each — wasteful
in long one-cell-wide corridors where the frontier stays tiny for
thousands of layers. When a large maze's combined frontier still holds
at most 8 cells after 48 layers, the maze is restarted with a plain
per-cell bidirectional BFS: frontier lists over a wall-padded grid, two
visited bytearrays keeping both sides' balls exact, unrolled neighbour
checks — no heap, no run-jumping, so its worst case is a simple linear
scan of the visited cells. That engine lives in a string in the same
`main.py` and is compiled with `exec` only on first use, so ordinary
batches never pay its compile time; the always-compiled tier stays
slim. The whole solver is this single file; the only import is the
standard library's `os`.

## Validation

Checked locally against an independent breadth-first-search oracle:

- The three public kit examples (`ex1-brief`, `ex2-edges`, `p1-practice`)
  reproduce the reference outputs byte-exactly and deterministically.
  Interleaved end-to-end benchmarking (interpreter start included,
  min of 7) against the previous counted entry measured about 5%
  faster over the three kit examples and over a synthetic suite
  (cave, dense, open, perfect, pocket, random, rooms, serpentine,
  small), with identical output on every file.
- 1,935 generated mazes in batches of 64 — random walls at several
  densities (including fully open), perfect mazes, 1- to 3-wide
  serpentines, spirals, combs, rooms, thin 2x120 / 120x2 strips, tiny
  grids, adjacent S/E, boxed-in starts and diagonal-only exits — all
  match the oracle, deterministically across repeated runs.
- Stress batches of seventeen 120x120 mazes (about 245,000 cells, near
  the 250,000-cell test bound) finish in at most about 162 ms end-to-end
  locally, keeping a wide margin under the 750 ms per-test cap even
  after the grader slowdown.

## Files

- `main.py` — the whole solver: entry point, parser, bitboard
  bidirectional BFS, corridor trigger, per-cell corridor BFS.
- `LICENSE` — MIT.
