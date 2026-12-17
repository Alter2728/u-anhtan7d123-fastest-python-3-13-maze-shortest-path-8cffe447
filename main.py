"""Fastest maze shortest-path solver (Python 3.13, standard library only).

Reads every maze in /input/<id>.in (mazes separated by one empty line) and
writes one answer per maze to /output/<id>.out: the fewest 4-directional
moves from S to E, or -1 when E cannot be reached.  The directories come
from MAKEFUN_INPUT_DIR / MAKEFUN_OUTPUT_DIR when set (grade-local process
driver), falling back to /input and /output.

No single search wins on every maze shape, so each maze is routed by cheap
features (size, wall density, aspect ratio, Manhattan distance) between
three exact searches, with bounded-cost aborts between them:

* Bucket A*: A* with the Manhattan heuristic.  Moving towards E keeps
  f = g + h unchanged and moving away raises it by 2, so two LIFO stacks
  (f and f + 2) replace the heap; depth-first order inside a bucket walks
  almost straight to E when the shortest path needs few detours.
* Bitset BFS: one Python big integer holds the frontier, so a whole BFS
  level is a few C-speed shifts/ORs.  Wins when the path is short
  relative to the grid; a frontier-width probe at level 48 detects
  corridors (where levels would run to tens of thousands) and switches.
* Cell BFS / bidirectional BFS over a flat list grid whose visited cells
  are overwritten with the wall byte, so each neighbour test is one
  comparison.  Wins on perfect mazes, serpentines and dense mazes.

A wall-free maze is answered directly with the Manhattan distance.
"""

import os

# Byte translation tables.
OPEN01 = bytes(0 if i in (10, 35) else 1 for i in range(256))   # wall/newline -> 0, else 1
NL_WALL = bytes(35 if i == 10 else i for i in range(256))       # newline -> '#'


def _grid(block, width):
    """Flat list grid, stride width (= columns + 1), wall rows top/bottom.

    The newline at the end of each maze row becomes a wall column, so
    left/right moves can never wrap to the neighbouring row, and the
    padded wall rows stop up/down moves off the grid.
    """
    wall = b"#" * width
    return list(wall + block.translate(NL_WALL) + b"#" + wall)


def cell_bfs(block, width, start, exit_):
    """Level-by-level BFS; visited cells are marked by writing '#'."""
    grid = _grid(block, width)
    start += width
    exit_ += width
    grid[start] = 35
    frontier = [start]
    dist = 0
    while frontier:
        dist += 1
        nxt = []
        append = nxt.append
        for x in frontier:
            n = x - 1
            if grid[n] != 35:
                if n == exit_:
                    return dist
                grid[n] = 35
                append(n)
            n = x + 1
            if grid[n] != 35:
                if n == exit_:
                    return dist
                grid[n] = 35
                append(n)
            n = x - width
            if grid[n] != 35:
                if n == exit_:
                    return dist
                grid[n] = 35
                append(n)
            n = x + width
            if grid[n] != 35:
                if n == exit_:
                    return dist
                grid[n] = 35
                append(n)
        frontier = nxt
    return -1


def bidir_bfs(block, width, start, exit_):
    """Bidirectional BFS expanding the smaller frontier each level.

    Cells visited from S are marked 1, from E marked 2, and dist[] holds
    each visited cell's distance from its own side, so a meeting edge
    gives an exact candidate answer; the search stops once the two
    frontier depths can no longer beat the best candidate.
    """
    grid = _grid(block, width)
    start += width
    exit_ += width
    grid[start] = 1
    grid[exit_] = 2
    dist = [0] * len(grid)
    front_a = [start]
    front_b = [exit_]
    depth_a = depth_b = 0
    best = None
    while front_a and front_b:
        if best is not None and depth_a + depth_b + 1 >= best:
            return best
        if len(front_a) <= len(front_b):
            depth_a += 1
            nxt = []
            append = nxt.append
            for x in front_a:
                for n in (x - 1, x + 1, x - width, x + width):
                    v = grid[n]
                    if v == 2:
                        cand = depth_a + dist[n]
                        if best is None or cand < best:
                            best = cand
                    elif v != 35 and v != 1:
                        grid[n] = 1
                        dist[n] = depth_a
                        append(n)
            front_a = nxt
        else:
            depth_b += 1
            nxt = []
            append = nxt.append
            for x in front_b:
                for n in (x - 1, x + 1, x - width, x + width):
                    v = grid[n]
                    if v == 1:
                        cand = depth_b + dist[n]
                        if best is None or cand < best:
                            best = cand
                    elif v != 35 and v != 2:
                        grid[n] = 2
                        dist[n] = depth_b
                        append(n)
            front_b = nxt
    return best if best is not None else -1


def bucket_astar(block, width, start, exit_, sr, sc, er, ec):
    """Bucket A* (Manhattan heuristic, LIFO buckets); None means abort.

    Stack entries pack (cell, row, col) into one int.  Neighbours are
    pushed least-preferred first so the move reducing the larger
    remaining axis is popped first.  The search aborts (returning None)
    when it is clearly exploring a wide detour band, so the caller can
    switch to a breadth-first method with only bounded wasted work.
    """
    wall = b"#" * width
    grid = bytearray(wall)
    grid += block.translate(NL_WALL)
    grid += b"#"
    grid += wall
    start += width
    exit_ += width
    manhattan = abs(sr - er) + abs(sc - ec)
    cur = [(start << 22) | ((sr + 1) << 11) | sc]
    nxt = []
    f = manhattan
    pops = 0
    while cur or nxt:
        if not cur:
            cur = nxt
            nxt = []
            f += 2
        code = cur.pop()
        pops += 1
        if pops & 1023 == 0 and (
            (pops > 4000 and f - manhattan >= 16)
            or (pops > 8000 and f - manhattan >= 12)
            or pops > 40000
        ):
            return None
        x = code >> 22
        if grid[x] == 35:
            continue
        r = (code >> 11) & 2047
        c = code & 2047
        if x == exit_:
            return f - (abs(r - 1 - er) + abs(c - ec))
        grid[x] = 35
        dr = er - (r - 1)
        dc = ec - c
        if abs(dr) >= abs(dc):
            n = x - 1
            if grid[n] != 35:
                (cur if dc < 0 else nxt).append((n << 22) | (r << 11) | (c - 1))
            n = x + 1
            if grid[n] != 35:
                (cur if dc > 0 else nxt).append((n << 22) | (r << 11) | (c + 1))
            n = x - width
            if grid[n] != 35:
                (cur if dr < 0 else nxt).append((n << 22) | ((r - 1) << 11) | c)
            n = x + width
            if grid[n] != 35:
                (cur if dr > 0 else nxt).append((n << 22) | ((r + 1) << 11) | c)
        else:
            n = x - width
            if grid[n] != 35:
                (cur if dr < 0 else nxt).append((n << 22) | ((r - 1) << 11) | c)
            n = x + width
            if grid[n] != 35:
                (cur if dr > 0 else nxt).append((n << 22) | ((r + 1) << 11) | c)
            n = x - 1
            if grid[n] != 35:
                (cur if dc < 0 else nxt).append((n << 22) | (r << 11) | (c - 1))
            n = x + 1
            if grid[n] != 35:
                (cur if dc > 0 else nxt).append((n << 22) | (r << 11) | (c + 1))
    return -1


def bitset_bfs(block, width, start, exit_, density):
    """Big-int bitset BFS; may return "cell"/"bidir" to request a switch.

    Bit i of each integer is cell i of the maze block (the newline bytes
    are wall bits, which also prevent row wrap).  The open-cell mask is
    built by splitting the 0/1-translated block into 8 strided slices:
    slice j holds cells j, j+8, j+16, ... as bytes, so shifting its
    little-endian integer by j puts every cell on its own bit.
    """
    t = block.translate(OPEN01)
    remaining = (
        int.from_bytes(t[0::8], "little")
        | (int.from_bytes(t[1::8], "little") << 1)
        | (int.from_bytes(t[2::8], "little") << 2)
        | (int.from_bytes(t[3::8], "little") << 3)
        | (int.from_bytes(t[4::8], "little") << 4)
        | (int.from_bytes(t[5::8], "little") << 5)
        | (int.from_bytes(t[6::8], "little") << 6)
        | (int.from_bytes(t[7::8], "little") << 7)
    )
    frontier = 1 << start
    target = 1 << exit_
    remaining ^= frontier
    dist = 0
    while True:
        frontier = (
            (frontier << 1)
            | (frontier >> 1)
            | (frontier << width)
            | (frontier >> width)
        ) & remaining
        if not frontier:
            return -1
        dist += 1
        if frontier & target:
            return dist
        remaining ^= frontier
        if dist == 48:
            # A frontier only a few cells wide after 48 levels means a
            # corridor/perfect maze: levels would run far too long here.
            if frontier.bit_count() <= 4:
                return "cell"
            if density >= 0.46:
                return "bidir"


def solve_maze(block):
    cols = block.find(10)
    if cols < 0:
        cols = len(block)
    width = cols + 1
    rows = (len(block) + 1) // width
    cells = rows * cols
    start = block.find(83)   # 'S'
    exit_ = block.find(69)   # 'E'
    sr, sc = divmod(start, width)
    er, ec = divmod(exit_, width)
    manhattan = abs(sr - er) + abs(sc - ec)
    walls = block.count(35)  # '#'
    if manhattan == 1 or walls == 0:
        return manhattan
    if cells < 2000:
        return cell_bfs(block, width, start, exit_)
    density = walls / cells
    try_bucket = density < 0.40
    # Aspect is only consulted for the elongated-maze bucket guard, so
    # skip the division on dense mazes that never try bucket A*.
    if try_bucket and density > 0.12 and max(rows, cols) > 3.5 * min(rows, cols):
        # Elongated random-wall mazes make bucket A* sweep a huge band;
        # isolated-pillar mazes (no adjacent walls) are exempt, the
        # depth-first bucket walk goes straight through them.
        if block.count(b"##") > walls * 0.05:
            try_bucket = False
    if try_bucket:
        answer = bucket_astar(block, width, start, exit_, sr, sc, er, ec)
        if answer is not None:
            return answer
    if density >= 0.53:
        return cell_bfs(block, width, start, exit_)
    if cols > rows * 2 and density < 0.40:
        return cell_bfs(block, width, start, exit_)
    if 0.34 <= density < 0.40:
        return cell_bfs(block, width, start, exit_)
    answer = bitset_bfs(block, width, start, exit_, density)
    if answer == "cell":
        return cell_bfs(block, width, start, exit_)
    if answer == "bidir":
        return bidir_bfs(block, width, start, exit_)
    return answer


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = None
    for entry in os.listdir(in_dir):
        if entry.endswith(".in"):
            name = entry
            break
    if name is None:
        return
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    answers = []
    if data.strip():
        append = answers.append
        solve = solve_maze
        for block in data.rstrip(b"\n").split(b"\n\n"):
            append(str(solve(block)))
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(out_dir, out_name), "w") as fh:
        fh.write("\n".join(answers))
        if answers:
            fh.write("\n")


if __name__ == "__main__":
    main()
