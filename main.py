import os
import base64
import lzma
import zlib

# Exact A* solver for the 4x4 sliding puzzle.
# Heuristic: Manhattan distance plus the residual of three disjoint
# five-tile pattern databases that also track the blank, read in the
# normal orientation and in the transposed orientation, taking the
# larger residual sum.  Each pattern table is stored as a residual
# minimum over blank positions (mins) plus a two-bit delta for the
# actual blank position, so a component value is mins + delta.
# The heuristic never overshoots: in each orientation the three
# groups partition the fifteen tiles, and a move slides exactly one
# tile, so it is charged to exactly one group in that orientation.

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

MANH = [[abs(c // 4 - (t - 1) // 4) + abs(c % 4 - (t - 1) % 4)
         for c in range(16)] for t in range(16)]
MD = [[0] * 256 for _ in range(16)]
for _t in range(16):
    for _blank in range(16):
        for _nb, _ in ADJ[_blank]:
            MD[_t][(_blank << 4) | _nb] = MANH[_t][_blank] - MANH[_t][_nb]

# Per tile: its group and slot shift in the normal reading, and its
# group and slot shift in the transposed reading.
TINFO = [None] * 16
for _t in range(1, 16):
    _gi = [i for i, tiles in enumerate(GROUPS) if _t in tiles][0]
    _slot = GROUPS[_gi].index(_t)
    _tgi = [i for i, tiles in enumerate(GROUPS) if TT[_t] in tiles][0]
    _tslot = [i for i, x in enumerate(GROUPS[_tgi]) if TT[x] == _t][0]
    TINFO[_t] = (_gi, 4 * _slot, _tgi, 4 * _tslot)

TRANS = [bytes((((b >> (2 * s)) & 3) * 2) for b in range(256))
         for s in range(4)]
BINFO = [(b >> 2, TRANS[b & 3], TP[b] >> 2, TRANS[TP[b] & 3])
         for b in range(16)]

GOAL = sum(t << (4 * (t - 1)) for t in range(1, 16))


def load_tables():
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "table.txt"), "rb") as f:
        mins_enc, delt_enc = f.read().split(b"\n\n", 1)
    mins_raw = lzma.decompress(base64.b64decode(mins_enc))
    delt_raw = zlib.decompress(base64.b64decode(delt_enc))
    mins = [mins_raw[i << 20:(i + 1) << 20] for i in range(3)]
    delt = [delt_raw[i << 22:(i + 1) << 22] for i in range(3)]
    return mins, delt


MINS, DELT = load_tables()


def solve(board):
    pos = [0] * 16
    for c, t in enumerate(board):
        pos[t] = c
    blank = pos[0]
    manh = 0
    for t in range(1, 16):
        manh += MANH[t][pos[t]]
    pidx = [0] * 6
    mins = [0] * 6
    for gi, tiles in enumerate(GROUPS):
        p = 0
        for slot, t in enumerate(tiles):
            p |= pos[t] << (4 * slot)
        pidx[gi] = p
        mins[gi] = MINS[gi][p]
        p = 0
        for slot, t in enumerate(tiles):
            p |= TP[pos[TT[t]]] << (4 * slot)
        pidx[3 + gi] = p
        mins[3 + gi] = MINS[gi][p]
    rmin = mins[0] + mins[1] + mins[2]
    rtmin = mins[3] + mins[4] + mins[5]
    d0, d1, d2 = DELT
    mn0, mn1, mn2 = MINS
    bq, tr, tbq, ttr = BINFO[blank]
    dn = tr[d0[(pidx[0] << 2) | bq]] + tr[d1[(pidx[1] << 2) | bq]] \
        + tr[d2[(pidx[2] << 2) | bq]]
    dt = ttr[d0[(pidx[3] << 2) | tbq]] + ttr[d1[(pidx[4] << 2) | tbq]] \
        + ttr[d2[(pidx[5] << 2) | tbq]]
    h = manh + max(rmin + dn, rtmin + dt)
    if h == 0:
        return 0
    state = 0
    for c, t in enumerate(board):
        state |= t << (4 * c)
    # Bucket A*: buckets[f][g] is a stack of nodes.  Within one f the
    # deepest nodes expand first, which reaches the goal with far
    # fewer expansions than a plain stack or queue.
    buckets = [[None] * 128 for _ in range(128)]
    buckets[h][0] = [(state, blank, manh, rmin, rtmin, tuple(pidx))]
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
                curf += 2
                curg = curf
        state, blank, manh, rmin, rtmin, pidx = stack.pop()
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
            bq, tr, tbq, ttr = BINFO[nb]
            dn = tr[d0[(npidx[0] << 2) | bq]] \
                + tr[d1[(npidx[1] << 2) | bq]] \
                + tr[d2[(npidx[2] << 2) | bq]]
            dt = ttr[d0[(npidx[3] << 2) | tbq]] \
                + ttr[d1[(npidx[4] << 2) | tbq]] \
                + ttr[d2[(npidx[5] << 2) | tbq]]
            r = nrmin + dn
            rt = nrtmin + dt
            nmanh = manh + MD[t][(blank << 4) | nb]
            nf = ng + nmanh + (r if r > rt else rt)
            node = (nstate, nb, nmanh, nrmin, nrtmin, tuple(npidx))
            lst = buckets[nf][ng]
            if lst is None:
                buckets[nf][ng] = [node]
            else:
                lst.append(node)
            if nf == curf and ng > curg:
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
