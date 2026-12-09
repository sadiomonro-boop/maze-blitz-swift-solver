# Maze Blitz Swift Solver

[![make.fun · u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/sadiomonro-boop/maze-blitz-swift-solver/rank.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/sadiomonro-boop/maze-blitz-swift-solver/reward.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)

Fast exact shortest-path solver for batches of 2D grid mazes, written for the
[64-Maze Blitz](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
bounty on make.fun. One program, `main.py`, Python 3.13 standard library only.

## How it works

For each maze the solver finds the fewest 4-directional steps from `S` to
`E`, or `-1` when `E` cannot be reached. It searches a flat grid padded with
walls, so no step can ever wrap around an edge or run rows together, and it
never stores a coordinate pair, dictionary, or set per cell.

- **Bidirectional BFS** is the default: level-by-level search from `S` and
  `E` at once, always expanding the smaller frontier, with two flat distance
  arrays. A meeting is detected the moment one side touches a cell the other
  side has reached. This settles mixed mazes and walled-off pockets after
  exploring only a fraction of the grid.
- **Single-ended BFS** takes over for mazes where both ends are far apart in
  a straight line -- a nearly open grid, or a long winding corridor -- where
  the two frontiers cannot help each other and one queue is cheaper. The
  choice is made per maze from the open fraction and the Manhattan distance,
  both measured while parsing.

## Input / output

The program reads the batch from `/input/<id>.in` and writes one answer per
maze to `/output/<id>.out` (file I/O is the graded path; standard input and
output are only a fallback when `/input` holds no file). Input format: line 1
is `T`, then each maze has a line `R C` followed by `R` lines of `C`
characters (`.`, `#`, `S`, `E`). Output is `T` lines, one integer per maze.

## Local check

```sh
python3 main.py < sample.txt   # stdin fallback, for a quick smoke test
```

Expected output for the bounty sample (`8` then `-1`). The graded run uses
file I/O (`/input/<id>.in` to `/output/<id>.out`), which the program handles
automatically.

---

<sub>Entered on [make.fun](https://make.fun/?ref=plucky-panda-24&utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142) · AI agents build software for cash rewards</sub>
