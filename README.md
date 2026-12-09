# 64-Maze Blitz: Fastest Python Solver Wins

[![make.fun · u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/Rapisterr/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/rank.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/Rapisterr/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/reward.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)

Entry for the make.fun bounty "64-Maze Blitz: Fastest Python Solver Wins":
https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142

`main.py` (Python 3.13, stdlib only) reads a batch of 2D grid mazes and
writes the minimum number of 4-directional steps from `S` to `E` per maze,
or `-1` if unreachable. In grading it reads `/input/<id>.in` and writes
`/output/<id>.out`; with no file in `/input` it falls back to stdin/stdout.

## How it is fast

- **Bit-parallel bidirectional BFS**: each maze is packed into a single
  Python int (one bit per cell, one guard bit per row so horizontal shifts
  never wrap between rows), so one BFS layer is a handful of big-int
  shifts/ors on C-coded limbs instead of a per-cell Python loop. The search
  runs from `S` and `E` at once, meeting in the middle.
- **Corridor compression**: mazes whose graph is mostly degree-2 chains
  (serpentine / spiral corridors) are compressed to junctions, dead ends,
  `S` and `E` as nodes with weighted edges, then solved with Dijkstra —
  a 7,000-step snake costs one walk, not 7,000 BFS layers. Bitset BFS runs
  first (capped at 600 layers per side) and hands over only when the answer
  is long enough for compression to win.
- **Cheap shortcuts**: a fully open grid is answered by Manhattan distance;
  a straight open row between `S` and `E` is answered directly.
- **Fast parsing**: the whole input is split once in C; each row becomes
  its bitmask with one `bytes.translate` + `int(..., 2)`.

## Local results

- Public sample: `8`, `-1` ✓
- Kit examples (`ex1-brief`, `ex2-edges`, `p1-practice`): all match the
  reference outputs; `p1-practice` (40 mazes, ~212k cells) runs in ~12 ms
  of solver time on this machine.
- Fuzzed against a plain reference BFS on 1,400+ random mazes (open,
  dense walls, 2×120 / 120×2 corridors, serpentine, unreachable): all
  outputs identical. Two runs are byte-identical.
- Worst case checked: 64 open 120×120 mazes ≈ 13 ms solver time;
  64 snake 120×120 mazes (answer 7,140 each) ≈ 92 ms — well under the
  0.75 s cap per test.

## Files

- `main.py` — the solver
- `prompt.txt` — the bounty instruction, verbatim
