"""64-Maze Blitz: fastest exact shortest-path solver for batches of grid mazes.

Reads one batch from /input/<id>.in and writes one answer per maze to
/output/<id>.out (file I/O is the graded path; the directories come from
MAKEFUN_INPUT_DIR / MAKEFUN_OUTPUT_DIR when the grader sets them, and
stdin/stdout is only a fallback when no input file exists). Each answer is
the fewest 4-directional steps from 'S' to 'E', or -1 when 'E' cannot be
reached.

How it is fast: the grid is held as one big integer, one bit per cell, with
a guard bit between rows so a shift can never wrap from one row into the
next. A whole BFS level is then a handful of big-int shifts and ANDs, which
CPython executes in C over all rows at once. That is the workhorse for
open, dense, room and cave mazes, where the frontier is wide.

A whole-grid level costs the same however narrow the frontier is, so it
loses on long winding corridors, where a plain per-cell search visits far
fewer cells. Two cheap probes decide per maze: a bounded whole-grid
expansion out of 'S' (and, when that is wide, out of 'E') that watches the
frontier stay at most four cells wide. A narrow start means a corridor, so
a single-ended flat BFS runs there; a narrow end with a wide start means a
winding maze with a long tail, so a bidirectional flat BFS runs there; when
both ends are wide the whole-grid bidirectional search runs, seeded with
the two probes' states so their levels are not expanded twice.

Everything returns the exact shortest distance: the bitset search is a
level-by-level BFS, the probes are exact BFS prefixes (a hit or an
exhausted frontier inside a probe settles the maze), and both flat
searches are plain breadth-first searches.
"""

import os
import sys

WALL = 35  # ord('#')
PROBE_LEVELS = 32
PROBE_WIDTH = 4
# Whole rows joined with '\n', then translated: wall or row guard -> '0',
# any open cell ('.', 'S', 'E') -> '1'; int(..., 2) builds the open mask.
_TR = bytes.maketrans(b'#SE.\n', b'01110')


def _bit(row, col, nrows, ncols):
    """Bit position of (row, col) in the whole-grid integer."""
    width = ncols + 1
    return (nrows - 1 - row) * width + (ncols - 1 - col)


def _probe(open_mask, width, start, target, limit):
    """Bounded whole-grid expansion out of `start`.

    Returns (status, depth, frontier, unvisited):
      status  1: the expansion reached `target` at `depth` steps.
      status -1: the frontier died out; `target` is unreachable.
      status  0: the frontier grew wider than PROBE_WIDTH cells at
                 `depth`; `frontier`/`unvisited` are that level's state.
      status  2: the frontier stayed narrow for all `limit` levels.
    The returned state is an exact BFS prefix, so a caller may keep
    expanding from it instead of starting over.
    """
    frontier = start
    unvisited = open_mask ^ start
    depth = 0
    while depth < limit:
        depth += 1
        nxt = (((frontier << 1) | (frontier >> 1)
                | (frontier << width) | (frontier >> width)) & unvisited)
        if nxt & target:
            return 1, depth, nxt, unvisited
        if not nxt:
            return -1, depth, nxt, unvisited
        unvisited ^= nxt
        if nxt.bit_count() > PROBE_WIDTH:
            return 0, depth, nxt, unvisited
        frontier = nxt
    return 2, depth, frontier, unvisited


def _wg_bidir(open_mask, width, start, goal):
    """Whole-grid bidirectional bitset BFS from scratch."""
    front_s = start
    front_e = goal
    unvis_s = open_mask ^ start
    unvis_e = open_mask ^ goal
    ds = de = 0
    while True:
        ds += 1
        nxt = (((front_s << 1) | (front_s >> 1)
                | (front_s << width) | (front_s >> width)) & unvis_s)
        if nxt & front_e:
            return ds + de
        if not nxt:
            return -1
        unvis_s ^= nxt
        front_s = nxt
        de += 1
        nxt = (((front_e << 1) | (front_e >> 1)
                | (front_e << width) | (front_e >> width)) & unvis_e)
        if nxt & front_s:
            return ds + de
        if not nxt:
            return -1
        unvis_e ^= nxt
        front_e = nxt


def _wg_bidir_seeded(open_mask, width, front_s, unvis_s, ds,
                     front_e, unvis_e, de):
    """Whole-grid bidirectional bitset BFS continuing two BFS prefixes.

    Only called when the two visited sets are disjoint, which means the
    true distance is at least ds + de, so the first frontier meeting the
    continued search finds is the exact shortest distance.
    """
    while True:
        ds += 1
        nxt = (((front_s << 1) | (front_s >> 1)
                | (front_s << width) | (front_s >> width)) & unvis_s)
        if nxt & front_e:
            return ds + de
        if not nxt:
            return -1
        unvis_s ^= nxt
        front_s = nxt
        de += 1
        nxt = (((front_e << 1) | (front_e >> 1)
                | (front_e << width) | (front_e >> width)) & unvis_e)
        if nxt & front_s:
            return ds + de
        if not nxt:
            return -1
        unvis_e ^= nxt
        front_e = nxt


def _build_flat(rows, nrows, ncols, sr, sc, er, ec):
    """Padded flat grid (walls around the edge) for the per-cell searches."""
    width = ncols + 2
    total = (nrows + 2) * width
    grid = bytearray(b'#' * total)
    for ri, row in enumerate(rows):
        base = (ri + 1) * width + 1
        grid[base:base + ncols] = row
    start = (sr + 1) * width + 1 + sc
    goal = (er + 1) * width + 1 + ec
    return grid, width, total, start, goal


def _flat_single(grid, width, n, start, goal):
    """Single-ended BFS over the flat grid, one queue, goal on enqueue."""
    dist = [0] * n
    dist[start] = 1
    queue = [start]
    append = queue.append
    head = 0
    g = grid
    w = width
    while head < len(queue):
        u = queue[head]
        head += 1
        du = dist[u]
        v = u - 1
        if not dist[v] and g[v] != WALL:
            if v == goal:
                return du
            dist[v] = du + 1
            append(v)
        v = u + 1
        if not dist[v] and g[v] != WALL:
            if v == goal:
                return du
            dist[v] = du + 1
            append(v)
        v = u - w
        if not dist[v] and g[v] != WALL:
            if v == goal:
                return du
            dist[v] = du + 1
            append(v)
        v = u + w
        if not dist[v] and g[v] != WALL:
            if v == goal:
                return du
            dist[v] = du + 1
            append(v)
    return -1


def _flat_bidir(grid, width, n, start, goal):
    """Bidirectional BFS over the flat grid, smaller frontier first.

    Two distance arrays (0 = unvisited, else distance + 1). Each round
    expands one whole level from the side whose current frontier is
    smaller; touching a cell the other side has reached settles the
    distance at once, and a side that grows nothing settles -1.
    """
    dist_s = [0] * n
    dist_e = [0] * n
    dist_s[start] = 1
    dist_e[goal] = 1
    q_s = [start]
    q_e = [goal]
    h_s = h_e = 0
    end_s = end_e = 1
    ds = de = 0
    g = grid
    w = width
    while True:
        if end_s - h_s <= end_e - h_e:
            ds += 1
            while h_s < end_s:
                u = q_s[h_s]
                h_s += 1
                v = u - 1
                if dist_e[v]:
                    return ds + dist_e[v] - 1
                if not dist_s[v] and g[v] != WALL:
                    dist_s[v] = ds + 1
                    q_s.append(v)
                v = u + 1
                if dist_e[v]:
                    return ds + dist_e[v] - 1
                if not dist_s[v] and g[v] != WALL:
                    dist_s[v] = ds + 1
                    q_s.append(v)
                v = u - w
                if dist_e[v]:
                    return ds + dist_e[v] - 1
                if not dist_s[v] and g[v] != WALL:
                    dist_s[v] = ds + 1
                    q_s.append(v)
                v = u + w
                if dist_e[v]:
                    return ds + dist_e[v] - 1
                if not dist_s[v] and g[v] != WALL:
                    dist_s[v] = ds + 1
                    q_s.append(v)
            if h_s == len(q_s):
                return -1
            end_s = len(q_s)
        else:
            de += 1
            while h_e < end_e:
                u = q_e[h_e]
                h_e += 1
                v = u - 1
                if dist_s[v]:
                    return dist_s[v] + de - 1
                if not dist_e[v] and g[v] != WALL:
                    dist_e[v] = de + 1
                    q_e.append(v)
                v = u + 1
                if dist_s[v]:
                    return dist_s[v] + de - 1
                if not dist_e[v] and g[v] != WALL:
                    dist_e[v] = de + 1
                    q_e.append(v)
                v = u - w
                if dist_s[v]:
                    return dist_s[v] + de - 1
                if not dist_e[v] and g[v] != WALL:
                    dist_e[v] = de + 1
                    q_e.append(v)
                v = u + w
                if dist_s[v]:
                    return dist_s[v] + de - 1
                if not dist_e[v] and g[v] != WALL:
                    dist_e[v] = de + 1
                    q_e.append(v)
            if h_e == len(q_e):
                return -1
            end_e = len(q_e)


def solve_maze(rows, nrows, ncols):
    """Solve one maze: parse it once, probe both ends, run the winner."""
    width = ncols + 1
    open_mask = int(b'\n'.join(rows).translate(_TR), 2)
    start = goal = 0
    sr = sc = er = ec = 0
    for r, row in enumerate(rows):
        j = row.find(b'S')
        if j >= 0:
            sr, sc = r, j
            start = 1 << _bit(r, j, nrows, ncols)
        j = row.find(b'E')
        if j >= 0:
            er, ec = r, j
            goal = 1 << _bit(r, j, nrows, ncols)
    status, depth, front, unvis = _probe(open_mask, width, start, goal,
                                         PROBE_LEVELS)
    if status == 1:
        return depth
    if status == -1:
        return -1
    if status == 2:
        # A corridor out of the start: walk it cell by cell.
        grid, w, total, s0, g0 = _build_flat(rows, nrows, ncols,
                                             sr, sc, er, ec)
        return _flat_single(grid, w, total, s0, g0)
    # The start opens up; check the end before committing to bitsets.
    status_e, depth_e, front_e, unvis_e = _probe(open_mask, width, goal,
                                                start, PROBE_LEVELS)
    if status_e == 1:
        return depth_e
    if status_e == -1:
        return -1
    if status_e == 2:
        # A long tail into the exit: search both ends cell by cell.
        grid, w, total, s0, g0 = _build_flat(rows, nrows, ncols,
                                             sr, sc, er, ec)
        return _flat_bidir(grid, w, total, s0, g0)
    # Both ends open up: continue the two probes as a bitset search.
    # The visited sets are disjoint exactly when the true distance is
    # at least the levels already expanded from both ends together.
    if ((unvis | unvis_e) & open_mask) == open_mask:
        return _wg_bidir_seeded(open_mask, width, front, unvis, depth,
                                front_e, unvis_e, depth_e)
    return _wg_bidir(open_mask, width, start, goal)


def solve_batch(data):
    """Parse a whole batch and return the answers as one text block."""
    if data[:3] == b'\xef\xbb\xbf':
        data = data[3:]
    toks = data.split()
    if not toks:
        return ''
    count = int(toks[0])
    pos = 1
    out = []
    for _ in range(count):
        nrows = int(toks[pos])
        ncols = int(toks[pos + 1])
        pos += 2
        rows = toks[pos:pos + nrows]
        pos += nrows
        out.append(str(solve_maze(rows, nrows, ncols)))
    return '\n'.join(out) + '\n'


def main():
    # The grader mounts the case input and output under /input and
    # /output, and names those mounts in the environment (MAKEFUN_INPUT_DIR
    # and MAKEFUN_OUTPUT_DIR) so the same program runs on every driver:
    # on the process driver they point at host directories instead.
    # Prefer the environment directory, but fall back to /input when it
    # is unset or does not exist; prefer a *.in file when several files
    # share the directory.
    out_dir = os.environ.get('MAKEFUN_OUTPUT_DIR', '/output')
    names = []
    in_dir = None
    cands = []
    env_dir = os.environ.get('MAKEFUN_INPUT_DIR')
    if env_dir:
        cands.append(env_dir)
    if '/input' not in cands:
        cands.append('/input')
    for cand in cands:
        try:
            got = os.listdir(cand)
        except OSError:
            continue
        if got:
            in_dir, names = cand, got
            break
    if names:
        ins = [n for n in names if n.endswith('.in')]
        name = sorted(ins)[0] if ins else sorted(names)[0]
        with open(os.path.join(in_dir, name), 'rb') as fh:
            data = fh.read()
        answers = solve_batch(data)
        os.makedirs(out_dir, exist_ok=True)
        stem = name[:-3] if name.endswith('.in') else name
        with open(os.path.join(out_dir, stem + '.out'), 'w') as fh:
            fh.write(answers)
    else:
        # Fallback only: no /input file, so use stdin/stdout instead.
        data = sys.stdin.buffer.read()
        if data:
            sys.stdout.write(solve_batch(data))


if __name__ == '__main__':
    main()
