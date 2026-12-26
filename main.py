import os
import base64
import lzma

# Exact A* solver for the 4x4 sliding puzzle.
# Heuristic: Manhattan distance plus a pattern-database residual.
# The first partition of the fifteen tiles into three groups of five
# uses blank-aware pattern tables, read in the normal orientation and
# in the transposed orientation.  A second partition contributes the
# minimum of its blank-aware tables over the blank position, again in
# both orientations.  The heuristic is the largest of those four
# residual sums added to the Manhattan distance.  It never overshoots:
# in each reading the three groups partition the tiles, and a move
# slides exactly one tile, so it is charged to exactly one group.
# The second partition's minimum can jump by more than one move, so
# the heuristic is admissible but not consistent; the search below
# therefore allows a board to be generated again with fewer moves and
# lets the bucket scan move back to a smaller f.

ADJ = []
for _c in range(16):
    _r, _co = divmod(_c, 4)
    _n = []
    if _r > 0:
        _n.append((_c - 4, 4 * (_c - 4)))
    if _r < 3:
        _n.append((_c + 4, 4 * (_c + 4)))
    if _co > 0:
        _n.append((_c - 1, 4 * (_c - 1)))
    if _co < 3:
        _n.append((_c + 1, 4 * (_c + 1)))
    ADJ.append(tuple(_n))

TP = [(c % 4) * 4 + c // 4 for c in range(16)]
TT = [0] * 16
for _t in range(1, 16):
    TT[_t] = TP[_t - 1] + 1

GROUPS = [(1, 2, 3, 5, 6), (4, 7, 8, 11, 12), (9, 10, 13, 14, 15)]
GROUPS2 = [(1, 2, 3, 6, 7), (4, 8, 11, 12, 15), (5, 9, 10, 13, 14)]

MANH = [[abs(c // 4 - (t - 1) // 4) + abs(c % 4 - (t - 1) % 4)
         for c in range(16)] for t in range(16)]
MD = [[0] * 256 for _ in range(16)]
for _t in range(16):
    for _blank in range(16):
        for _nb, _ in ADJ[_blank]:
            MD[_t][(_blank << 4) | _nb] = MANH[_t][_blank] - MANH[_t][_nb]


def tile_info(groups):
    # Per tile: its group and slot shift in the normal reading, and
    # its group and slot shift in the transposed reading.
    info = [None] * 16
    for t in range(1, 16):
        gi = [i for i, tiles in enumerate(groups) if t in tiles][0]
        slot = groups[gi].index(t)
        tgi = [i for i, tiles in enumerate(groups) if TT[t] in tiles][0]
        tslot = [i for i, x in enumerate(groups[tgi]) if TT[x] == t][0]
        info[t] = (gi, 4 * slot, tgi, 4 * tslot)
    return info


TINFO = tile_info(GROUPS)
TINFO2 = tile_info(GROUPS2)

TRANS = [bytes((((b >> (2 * s)) & 3) * 2) for b in range(256))
         for s in range(4)]
BINFO = [(b >> 2, TRANS[b & 3], TP[b] >> 2, TRANS[TP[b] & 3])
         for b in range(16)]

GOAL = sum(t << (4 * (t - 1)) for t in range(1, 16))


def load_tables():
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "table.txt"), "rb") as f:
        raw = lzma.decompress(base64.b64decode(f.read()))
    # Layout: three mins tables (1 MiB each), three packed delta
    # tables (4 MiB each), three second-partition mins tables.
    mins = [raw[i << 20:(i + 1) << 20] for i in range(3)]
    delt = [raw[(3 + 4 * i) << 20:(7 + 4 * i) << 20] for i in range(3)]
    mins2 = [raw[(15 + i) << 20:(16 + i) << 20] for i in range(3)]
    return mins, delt, mins2


MINS, DELT, MINS2 = load_tables()


def init_pidx(groups, mins_tables, pos):
    pidx = [0] * 6
    mins = [0] * 6
    for gi, tiles in enumerate(groups):
        p = 0
        for slot, t in enumerate(tiles):
            p |= pos[t] << (4 * slot)
        pidx[gi] = p
        mins[gi] = mins_tables[gi][p]
        p = 0
        for slot, t in enumerate(tiles):
            p |= TP[pos[TT[t]]] << (4 * slot)
        pidx[3 + gi] = p
        mins[3 + gi] = mins_tables[gi][p]
    return pidx, mins


def solve(board):
    pos = [0] * 16
    for c, t in enumerate(board):
        pos[t] = c
    blank = pos[0]
    manh = 0
    for t in range(1, 16):
        manh += MANH[t][pos[t]]
    pidx, mins = init_pidx(GROUPS, MINS, pos)
    pidx2, mins2 = init_pidx(GROUPS2, MINS2, pos)
    rmin = mins[0] + mins[1] + mins[2]
    rtmin = mins[3] + mins[4] + mins[5]
    rmin2 = mins2[0] + mins2[1] + mins2[2]
    rtmin2 = mins2[3] + mins2[4] + mins2[5]
    d0, d1, d2 = DELT
    mn0, mn1, mn2 = MINS
    mk0, mk1, mk2 = MINS2
    bq, tr, tbq, ttr = BINFO[blank]
    dn = tr[d0[(pidx[0] << 2) | bq]] + tr[d1[(pidx[1] << 2) | bq]] \
        + tr[d2[(pidx[2] << 2) | bq]]
    dt = ttr[d0[(pidx[3] << 2) | tbq]] + ttr[d1[(pidx[4] << 2) | tbq]] \
        + ttr[d2[(pidx[5] << 2) | tbq]]
    h = manh + max(rmin + dn, rtmin + dt, rmin2, rtmin2)
    if h == 0:
        return 0
    state = 0
    for c, t in enumerate(board):
        state |= t << (4 * c)
    # Bucket A*: buckets[f][g] is a stack of nodes.  Within one f the
    # deepest nodes expand first, which reaches the goal with far
    # fewer expansions than a plain stack or queue.
    buckets = [[None] * 128 for _ in range(128)]
    buckets[h][0] = [(state, blank, manh, rmin, rtmin, tuple(pidx),
                      rmin2, rtmin2, tuple(pidx2))]
    seen = {state: 0}
    seen_get = seen.get
    curf = h
    curg = 0
    while True:
        while True:
            stack = buckets[curf][curg]
            if stack:
                break
            curg -= 1
            if curg < 0:
                curf += 1
                curg = curf
        state, blank, manh, rmin, rtmin, pidx, rmin2, rtmin2, pidx2 = \
            stack.pop()
        g = curg
        if seen_get(state, 999) < g:
            continue
        if state == GOAL:
            return g
        ng = g + 1
        shift_blank = 4 * blank
        tp_blank = TP[blank]
        for nb, shift_nb in ADJ[blank]:
            t = (state >> shift_nb) & 15
            nstate = state ^ (t << shift_nb) ^ (t << shift_blank)
            if seen_get(nstate, 999) <= ng:
                continue
            seen[nstate] = ng
            gi, shift, tgi, tshift = TINFO[t]
            npidx = list(pidx)
            old = npidx[gi]
            npidx[gi] = old + ((blank - nb) << shift)
            told = npidx[3 + tgi]
            npidx[3 + tgi] = told + ((tp_blank - TP[nb]) << tshift)
            if gi == 0:
                nrmin = rmin - mn0[old] + mn0[npidx[0]]
            elif gi == 1:
                nrmin = rmin - mn1[old] + mn1[npidx[1]]
            else:
                nrmin = rmin - mn2[old] + mn2[npidx[2]]
            if tgi == 0:
                nrtmin = rtmin - mn0[told] + mn0[npidx[3]]
            elif tgi == 1:
                nrtmin = rtmin - mn1[told] + mn1[npidx[4]]
            else:
                nrtmin = rtmin - mn2[told] + mn2[npidx[5]]
            gi2, shift2, tgi2, tshift2 = TINFO2[t]
            npidx2 = list(pidx2)
            old2 = npidx2[gi2]
            npidx2[gi2] = old2 + ((blank - nb) << shift2)
            told2 = npidx2[3 + tgi2]
            npidx2[3 + tgi2] = told2 + ((tp_blank - TP[nb]) << tshift2)
            if gi2 == 0:
                nrmin2 = rmin2 - mk0[old2] + mk0[npidx2[0]]
            elif gi2 == 1:
                nrmin2 = rmin2 - mk1[old2] + mk1[npidx2[1]]
            else:
                nrmin2 = rmin2 - mk2[old2] + mk2[npidx2[2]]
            if tgi2 == 0:
                nrtmin2 = rtmin2 - mk0[told2] + mk0[npidx2[3]]
            elif tgi2 == 1:
                nrtmin2 = rtmin2 - mk1[told2] + mk1[npidx2[4]]
            else:
                nrtmin2 = rtmin2 - mk2[told2] + mk2[npidx2[5]]
            bq, tr, tbq, ttr = BINFO[nb]
            dn = tr[d0[(npidx[0] << 2) | bq]] \
                + tr[d1[(npidx[1] << 2) | bq]] \
                + tr[d2[(npidx[2] << 2) | bq]]
            dt = ttr[d0[(npidx[3] << 2) | tbq]] \
                + ttr[d1[(npidx[4] << 2) | tbq]] \
                + ttr[d2[(npidx[5] << 2) | tbq]]
            nmanh = manh + MD[t][(blank << 4) | nb]
            nf = ng + nmanh + max(nrmin + dn, nrtmin + dt,
                                  nrmin2, nrtmin2)
            node = (nstate, nb, nmanh, nrmin, nrtmin, tuple(npidx),
                    nrmin2, nrtmin2, tuple(npidx2))
            lst = buckets[nf][ng]
            if lst is None:
                buckets[nf][ng] = [node]
            else:
                lst.append(node)
            if nf < curf:
                curf = nf
                curg = ng
            elif nf == curf and ng > curg:
                curg = ng


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    names = [n for n in os.listdir(in_dir) if n.endswith(".in")]
    names.sort()
    for name in names:
        with open(os.path.join(in_dir, name), "rb") as f:
            nums = list(map(int, f.read().split()))
        answers = []
        for i in range(0, len(nums), 16):
            answers.append(str(solve(nums[i:i + 16])))
        out_name = name[:-3] + ".out"
        with open(os.path.join(out_dir, out_name), "w") as f:
            f.write("\n".join(answers))
            if answers:
                f.write("\n")


if __name__ == "__main__":
    main()
