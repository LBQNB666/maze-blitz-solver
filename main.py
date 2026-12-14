import os
import sys

# Translate a grid row to a binary string: wall -> 0, anything else -> 1.
_ROW_TABLE = bytes.maketrans(b"#SE.", b"0111")


def _deque_bfs(rows, cols, grid_rows, start, goal):
    """Bidirectional BFS over cells; best when corridors are long."""
    width = cols + 2
    padded = b"#" * width + b"#" + b"##".join(grid_rows) + b"#" + b"#" * width
    s = (start // cols + 1) * width + (start % cols) + 1
    e = (goal // cols + 1) * width + (goal % cols) + 1
    # dist[p] > 0: reached from S at distance dist[p]-1.
    # dist[p] < 0: reached from E at distance -dist[p]-1.
    dist = [0] * len(padded)
    dist[s] = 1
    dist[e] = -1
    queue_a = [s]
    queue_b = [e]
    dist_a = 0
    dist_b = 0
    wall = 35  # '#'
    while queue_a and queue_b:
        if len(queue_a) <= len(queue_b):
            dist_a += 1
            mark = dist_a + 1
            next_queue = []
            append = next_queue.append
            for p in queue_a:
                n = p - 1
                if padded[n] != wall:
                    d = dist[n]
                    if d == 0:
                        dist[n] = mark
                        append(n)
                    elif d < 0:
                        return dist_a - d - 1
                n = p + 1
                if padded[n] != wall:
                    d = dist[n]
                    if d == 0:
                        dist[n] = mark
                        append(n)
                    elif d < 0:
                        return dist_a - d - 1
                n = p - width
                if padded[n] != wall:
                    d = dist[n]
                    if d == 0:
                        dist[n] = mark
                        append(n)
                    elif d < 0:
                        return dist_a - d - 1
                n = p + width
                if padded[n] != wall:
                    d = dist[n]
                    if d == 0:
                        dist[n] = mark
                        append(n)
                    elif d < 0:
                        return dist_a - d - 1
            queue_a = next_queue
        else:
            dist_b += 1
            mark = -dist_b - 1
            next_queue = []
            append = next_queue.append
            for p in queue_b:
                n = p - 1
                if padded[n] != wall:
                    d = dist[n]
                    if d == 0:
                        dist[n] = mark
                        append(n)
                    elif d > 0:
                        return dist_b + d - 1
                n = p + 1
                if padded[n] != wall:
                    d = dist[n]
                    if d == 0:
                        dist[n] = mark
                        append(n)
                    elif d > 0:
                        return dist_b + d - 1
                n = p - width
                if padded[n] != wall:
                    d = dist[n]
                    if d == 0:
                        dist[n] = mark
                        append(n)
                    elif d > 0:
                        return dist_b + d - 1
                n = p + width
                if padded[n] != wall:
                    d = dist[n]
                    if d == 0:
                        dist[n] = mark
                        append(n)
                    elif d > 0:
                        return dist_b + d - 1
            queue_b = next_queue
    return -1


def solve_maze(rows, cols, grid_rows):
    """Exact shortest path length from S to E, or -1.

    Bitmask bidirectional BFS: each frontier is one big integer, so a whole
    BFS level expands with a few C-level shifts. One separator bit between
    rows stops horizontal wrap-around. If the frontiers are still tiny after
    40 expansions the maze is corridor-like and a cell-level BFS is faster,
    so hand over to it.
    """
    joined = b"".join(grid_rows)
    start = joined.find(b"S")
    goal = joined.find(b"E")
    if start < 0 or goal < 0:
        return -1
    width = cols + 1
    open_mask = int(b"#".join(grid_rows).translate(_ROW_TABLE), 2)
    total_bits = rows * width - 1

    def cell_bit(index):
        r, c = divmod(index, cols)
        return 1 << (total_bits - 1 - (r * width + c))

    front_a = cell_bit(start)
    front_b = cell_bit(goal)
    seen_a = front_a
    seen_b = front_b
    unseen_a = open_mask & ~seen_a
    unseen_b = open_mask & ~seen_b
    dist_a = 0
    dist_b = 0
    expansions = 0
    while front_a and front_b:
        count_a = front_a.bit_count()
        count_b = front_b.bit_count()
        if expansions == 40 and count_a < 8 and count_b < 8:
            return _deque_bfs(rows, cols, grid_rows, start, goal)
        expansions += 1
        if count_a <= count_b:
            f = front_a
            nxt = ((f >> 1) | (f << 1) | (f >> width) | (f << width)) & unseen_a
            dist_a += 1
            if nxt & seen_b:
                return dist_a + dist_b
            seen_a |= nxt
            unseen_a &= ~nxt
            front_a = nxt
        else:
            f = front_b
            nxt = ((f >> 1) | (f << 1) | (f >> width) | (f << width)) & unseen_b
            dist_b += 1
            if nxt & seen_a:
                return dist_a + dist_b
            seen_b |= nxt
            unseen_b &= ~nxt
            front_b = nxt
    return -1


def solve(data):
    tokens = data.split()
    if not tokens:
        return b""
    t = int(tokens[0])
    pos = 1
    out = []
    for _ in range(t):
        rows = int(tokens[pos])
        cols = int(tokens[pos + 1])
        pos += 2
        grid_rows = tokens[pos:pos + rows]
        pos += rows
        out.append(str(solve_maze(rows, cols, grid_rows)))
    return ("\n".join(out) + "\n").encode()


def main():
    input_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    output_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    data = None
    out_path = None
    try:
        names = os.listdir(input_dir)
    except OSError:
        names = []
    for name in names:
        if name.endswith(".in"):
            with open(os.path.join(input_dir, name), "rb") as fh:
                data = fh.read()
            out_path = os.path.join(output_dir, name[:-3] + ".out")
            break
    if data is None:
        data = sys.stdin.buffer.read()
    result = solve(data)
    if out_path is not None:
        os.makedirs(output_dir, exist_ok=True)
        with open(out_path, "wb") as fh:
            fh.write(result)
    else:
        sys.stdout.buffer.write(result)


if __name__ == "__main__":
    main()
