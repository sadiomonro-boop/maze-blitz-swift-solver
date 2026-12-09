"""64-Maze Blitz: fastest exact shortest-path solver for batches of grid mazes.

Reads one batch from /input/<id>.in and writes one answer per maze to
/output/<id>.out (file I/O is the graded path; the directories come from
MAKEFUN_INPUT_DIR / MAKEFUN_OUTPUT_DIR when the grader sets them, and
stdin/stdout is only a fallback when no input file exists). Each answer is the fewest 4-directional
steps from 'S' to 'E', or -1 when 'E' cannot be reached.

Method: a bidirectional breadth-first search over a flat grid padded with
walls, expanding level by level from the side whose current frontier is
smaller. Two distance arrays (0 = unvisited, otherwise distance + 1) let a
meeting be detected the moment either side touches a cell the other side
has already reached, which settles long or unreachable mazes after
exploring only a fraction of the grid. When the two ends are far apart on
a nearly open grid the two frontiers cannot help each other, so a plain
single-ended BFS with one queue is used instead; everywhere else the
bidirectional search wins -- in particular when one end sits in a small
walled pocket, where a single-ended search would walk the whole open grid
before giving up while the pocket side exhausts itself in a few steps.
A bounded probe from the start tells a narrow corridor apart from open
ground: when the frontier stays tiny for a few hundred cells, the plain
search is used there too.
The choice is made per maze from two cheap features (open fraction,
Manhattan distance) measured while parsing, plus the probe.
"""

import os
import sys

WALL = 35  # ord('#')


def solve_bidir(grid, width, n, start, goal):
    """Bidirectional BFS. Returns the shortest S->E distance, or -1."""
    dist_s = [0] * n
    dist_e = [0] * n
    dist_s[start] = 1
    dist_e[goal] = 1
    q_s = [start]
    q_e = [goal]
    ap_s = q_s.append
    ap_e = q_e.append
    h_s = 0
    h_e = 0
    end_s = 1
    end_e = 1
    ds = 0
    de = 0
    g = grid
    w = width
    while True:
        if end_s - h_s <= end_e - h_e:
            # One level out from S; nodes on it sit at depth ds.
            ds += 1
            while h_s < end_s:
                u = q_s[h_s]
                h_s += 1
                v = u - 1
                if dist_e[v]:
                    return ds + dist_e[v] - 1
                if not dist_s[v] and g[v] != WALL:
                    dist_s[v] = ds + 1
                    ap_s(v)
                v = u + 1
                if dist_e[v]:
                    return ds + dist_e[v] - 1
                if not dist_s[v] and g[v] != WALL:
                    dist_s[v] = ds + 1
                    ap_s(v)
                v = u - w
                if dist_e[v]:
                    return ds + dist_e[v] - 1
                if not dist_s[v] and g[v] != WALL:
                    dist_s[v] = ds + 1
                    ap_s(v)
                v = u + w
                if dist_e[v]:
                    return ds + dist_e[v] - 1
                if not dist_s[v] and g[v] != WALL:
                    dist_s[v] = ds + 1
                    ap_s(v)
            if h_s == len(q_s):
                return -1
            end_s = len(q_s)
        else:
            # One level out from E; symmetric to the S side.
            de += 1
            while h_e < end_e:
                u = q_e[h_e]
                h_e += 1
                v = u - 1
                if dist_s[v]:
                    return dist_s[v] + de - 1
                if not dist_e[v] and g[v] != WALL:
                    dist_e[v] = de + 1
                    ap_e(v)
                v = u + 1
                if dist_s[v]:
                    return dist_s[v] + de - 1
                if not dist_e[v] and g[v] != WALL:
                    dist_e[v] = de + 1
                    ap_e(v)
                v = u - w
                if dist_s[v]:
                    return dist_s[v] + de - 1
                if not dist_e[v] and g[v] != WALL:
                    dist_e[v] = de + 1
                    ap_e(v)
                v = u + w
                if dist_s[v]:
                    return dist_s[v] + de - 1
                if not dist_e[v] and g[v] != WALL:
                    dist_e[v] = de + 1
                    ap_e(v)
            if h_e == len(q_e):
                return -1
            end_e = len(q_e)


def solve_single(grid, width, n, start, goal):
    """Single-ended BFS with one queue. Returns the distance, or -1."""
    dist = [0] * n
    dist[start] = 1
    queue = [start]
    ap = queue.append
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
            ap(v)
        v = u + 1
        if not dist[v] and g[v] != WALL:
            if v == goal:
                return du
            dist[v] = du + 1
            ap(v)
        v = u - w
        if not dist[v] and g[v] != WALL:
            if v == goal:
                return du
            dist[v] = du + 1
            ap(v)
        v = u + w
        if not dist[v] and g[v] != WALL:
            if v == goal:
                return du
            dist[v] = du + 1
            ap(v)
    return -1


def corridor_like(grid, width, n, start, budget=384):
    """Bounded BFS from start; True when the frontier stays narrow.

    Expands at most `budget` cells level by level and reports whether
    every level held at most four cells. A one-cell-wide corridor (or a
    tiny component) never widens, so a plain BFS is cheapest there; an
    open or dense maze widens within a few levels, so the bidirectional
    search earns its keep. The probe only routes between two solvers
    that both return the exact answer, so it cannot change a result.
    """
    seen = bytearray(n)
    seen[start] = 1
    cur = [start]
    g = grid
    w = width
    expanded = 0
    while cur:
        if len(cur) > 4:
            return False
        if expanded + len(cur) > budget:
            return True
        expanded += len(cur)
        nxt = []
        ap = nxt.append
        for u in cur:
            v = u - 1
            if not seen[v] and g[v] != WALL:
                seen[v] = 1
                ap(v)
            v = u + 1
            if not seen[v] and g[v] != WALL:
                seen[v] = 1
                ap(v)
            v = u - w
            if not seen[v] and g[v] != WALL:
                seen[v] = 1
                ap(v)
            v = u + w
            if not seen[v] and g[v] != WALL:
                seen[v] = 1
                ap(v)
        cur = nxt
    return True


def solve_maze(rows, nrows, ncols):
    """Build the padded grid for one maze and solve it."""
    width = ncols + 2
    total = (nrows + 2) * width
    grid = bytearray(b'#' * total)
    start = goal = -1
    start_r = start_c = goal_r = goal_c = 0
    for ri, row in enumerate(rows):
        base = (ri + 1) * width + 1
        grid[base:base + ncols] = row
        j = row.find(b'S')
        if j >= 0:
            start = base + j
            start_r, start_c = ri, j
        j = row.find(b'E')
        if j >= 0:
            goal = base + j
            goal_r, goal_c = ri, j
    # Far-apart ends on a near-open grid gain nothing from searching both
    # ends: one queue is cheaper than two distance arrays. Sparse mazes
    # stay bidirectional unless the probe finds a narrow corridor: when
    # one end is shut in a small pocket, the pocket side exhausts itself
    # in a few steps instead of the search walking the whole open
    # component before concluding -1.
    manhattan = abs(start_r - goal_r) + abs(start_c - goal_c)
    if manhattan * 10 >= 9 * (nrows + ncols):
        walls = 0
        for row in rows:
            walls += row.count(b'#')
        cells = nrows * ncols
        if (cells - walls) * 100 >= 99 * cells:
            return solve_single(grid, width, total, start, goal)
        if corridor_like(grid, width, total, start):
            return solve_single(grid, width, total, start, goal)
    return solve_bidir(grid, width, total, start, goal)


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
