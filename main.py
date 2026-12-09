"""64-Maze Blitz: fastest Python shortest-path solver.

Bit-parallel bidirectional BFS with a whole-grid int, plus corridor
compression for long thin mazes (serpentine / spiral / braided): junctions,
dead ends, S and E become graph nodes, degree-2 chains become weighted
edges, Dijkstra finishes. Compression is used only when nodes are under a
quarter of the open cells; dense or open mazes stay on bitset BFS.

I/O contract: in grading the batch is read from /input/<id>.in and answers
go to /output/<id>.out (on the process driver the harness hands those
directories over as MAKEFUN_INPUT_DIR / MAKEFUN_OUTPUT_DIR instead). When
no input directory holds a file, fall back to stdin/stdout (the listing's
sample check pipes through stdin/stdout).
"""

import heapq
import os
import sys

# bytes translation: '#' -> b'0', every other grid char -> b'1'
_TAB_ASCII = bytes(48 if c == 35 else 49 for c in range(256))
# bytes translation: '#' -> 0, every other grid char -> 1
_TAB_01 = bytes(0 if c == 35 else 1 for c in range(256))


def bitset_bfs(open_grid, w, s_bit, e_bit, cap=None):
    """Bidirectional bitset BFS. With cap set, returns None when both sides
    have expanded cap layers without meeting (undecided); -1 is definitive
    (a side ran out of frontier), as is any integer answer."""
    fs = s_bit
    fe = e_bit
    vs = s_bit
    ve = e_bit
    ds = 0
    de = 0
    while True:
        if cap is None or ds < cap:
            # expand the S side one layer
            nf = ((fs << 1) | (fs >> 1) | (fs << w) | (fs >> w)) & open_grid
            nf &= ~vs
            if not nf:
                return -1
            if nf & fe:
                return ds + de + 1
            vs |= nf
            fs = nf
            ds += 1
        if cap is None or de < cap:
            # expand the E side one layer
            nf = ((fe << 1) | (fe >> 1) | (fe << w) | (fe >> w)) & open_grid
            nf &= ~ve
            if not nf:
                return -1
            if nf & fs:
                return ds + de + 1
            ve |= nf
            fe = nf
            de += 1
        if cap is not None and ds >= cap and de >= cap:
            return None


def compressed(w, r, c, s_pos, e_pos, g, nodes):
    """Shortest path via the node graph; -1 if E is unreachable.

    g: bytearray indexed by bit position + w (w cells of wall padding at the
    front, so cur - w never indexes below 0); 1 = open. nodes: int mask
    (bit positions) of S, E, junctions (degree >= 3) and dead ends.
    """
    off = w
    n = (r + 2) * w
    node = bytearray(n)
    done = bytearray(n)
    m = nodes
    while m:
        b = m & -m
        node[(b.bit_length() - 1) + off] = 1
        m ^= b
    adj = {}
    m = nodes
    while m:
        b = m & -m
        u = b.bit_length() - 1
        m ^= b
        gu = u + off
        edges = []
        for d in (1, -1, w, -w):
            v = gu + d
            if not g[v] or (not node[v] and done[v]):
                continue
            prev = gu
            cur = v
            steps = 1
            while not node[cur]:
                done[cur] = 1
                nxt = cur + d
                if not g[nxt] or nxt == prev:
                    if d == 1 or d == -1:
                        if g[cur + w] and cur + w != prev:
                            nxt = cur + w
                        elif g[cur - w] and cur - w != prev:
                            nxt = cur - w
                        else:
                            nxt = cur - d
                    else:
                        if g[cur + 1] and cur + 1 != prev:
                            nxt = cur + 1
                        elif g[cur - 1] and cur - 1 != prev:
                            nxt = cur - 1
                        else:
                            nxt = cur - d
                prev, cur = cur, nxt
                d = cur - prev
                steps += 1
            vend = cur - off
            edges.append((vend, steps))
            if vend != u:
                adj.setdefault(vend, []).append((u, steps))
        if edges:
            adj.setdefault(u, []).extend(edges)
    dist = {s_pos: 0}
    pq = [(0, s_pos)]
    while pq:
        du, u = heapq.heappop(pq)
        if du != dist[u]:
            continue
        if u == e_pos:
            return du
        for v, wgt in adj.get(u, ()):
            nd = du + wgt
            if nd < dist.get(v, 1 << 62):
                dist[v] = nd
                heapq.heappush(pq, (nd, v))
    return -1


def solve_maze(open_grid, w, r, c, s_bit, e_bit, rows):
    """Shortest 4-directional steps from S to E, or -1.

    open_grid: int with 1-bits on open cells (S/E included), 0 on walls
    and on every row guard bit. w: row stride (C + 1). s_bit/e_bit: bit
    positions of S and E. rows: the maze's row byte strings (for the
    corridor walk, built lazily only when compression is chosen).
    """
    s_pos = s_bit.bit_length() - 1
    e_pos = e_bit.bit_length() - 1
    sr, sb = divmod(s_pos, w)
    er, eb = divmod(e_pos, w)
    # fully open grid: the Manhattan distance is the answer
    op = open_grid.bit_count()
    if op == r * c:
        return abs(sr - er) + abs(sb - eb)
    # same row with a straight open corridor between S and E
    if sr == er:
        lo = sb if sb < eb else eb
        hi = eb if sb < eb else sb
        rowbits = (open_grid >> (sr * w)) & ((1 << c) - 1)
        seg = (1 << (hi + 1)) - (1 << lo)
        if rowbits & seg == seg:
            return hi - lo
    # node analysis for corridor compression
    left = open_grid << 1
    right = open_grid >> 1
    up = open_grid << w
    down = open_grid >> w
    junc = (((left & right) & (up | down)) | ((up & down) & (left | right))) & open_grid
    dead = (left ^ right ^ up ^ down) & ~junc & open_grid
    nodes = junc | dead | s_bit | e_bit
    nn = nodes.bit_count()
    if nn <= 12:
        # (near-)pure corridor: a couple of nodes at most, so the walk is
        # cheap and the bitset BFS would burn layers on the long chain.
        g = bytearray((r + 2) * w)
        for row, line in enumerate(rows):
            g[w + row * w: w + row * w + c] = line.translate(_TAB_01)[::-1]
        return compressed(w, r, c, s_pos, e_pos, g, nodes)
    if nn * 4 < op:
        # corridor-like maze: bitset BFS first (fast when the answer is
        # short); if it runs past 600 layers per side, the answer is long
        # and the compressed graph wins, so switch to it.
        ans = bitset_bfs(open_grid, w, s_bit, e_bit, cap=600)
        if ans is None:
            g = bytearray((r + 2) * w)
            for row, line in enumerate(rows):
                g[w + row * w: w + row * w + c] = line.translate(_TAB_01)[::-1]
            ans = compressed(w, r, c, s_pos, e_pos, g, nodes)
        return ans
    return bitset_bfs(open_grid, w, s_bit, e_bit)


def solve_all(data):
    toks = data.split()
    if not toks:
        return b""
    t = int(toks[0])
    out = []
    i = 1
    nt = len(toks)
    for _ in range(t):
        if i + 2 > nt:
            break
        r = int(toks[i])
        c = int(toks[i + 1])
        i += 2
        w = c + 1
        open_grid = 0
        s_bit = 0
        e_bit = 0
        rows = toks[i:i + r]
        i += r
        for row, line in enumerate(rows):
            j = line.find(b"S")
            if j >= 0:
                s_bit = 1 << (row * w + c - 1 - j)
            j = line.find(b"E")
            if j >= 0:
                e_bit = 1 << (row * w + c - 1 - j)
            open_grid |= int(line.translate(_TAB_ASCII), 2) << (row * w)
        out.append(str(solve_maze(open_grid, w, r, c, s_bit, e_bit, rows)))
    return ("\n".join(out) + "\n").encode()


def main():
    # The harness mounts the batch and the output directory at /input and
    # /output; on the process driver it hands them over as MAKEFUN_INPUT_DIR
    # and MAKEFUN_OUTPUT_DIR instead (in a container those hold /input and
    # /output themselves), so read the variables first, literal paths second.
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    try:
        names = os.listdir(in_dir)
    except OSError:
        names = []
    if names:
        name = names[0]
        with open(in_dir + "/" + name, "rb") as f:
            data = f.read()
        out = solve_all(data)
        try:
            os.makedirs(out_dir, exist_ok=True)
        except OSError:
            pass
        oname = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
        with open(out_dir + "/" + oname, "wb") as f:
            f.write(out)
    else:
        sys.stdout.buffer.write(solve_all(sys.stdin.buffer.read()))
        sys.stdout.buffer.flush()


if __name__ == "__main__":
    main()
