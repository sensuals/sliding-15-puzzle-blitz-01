# sliding-15-puzzle-blitz-01

[![make.fun · u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012](https://make.fun/badge/u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012.svg)](https://make.fun/bounty/u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012)
[![rank](https://make.fun/badge/u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012/sensuals/sliding-15-puzzle-blitz-01/rank.svg)](https://make.fun/bounty/u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012)
[![reward](https://make.fun/badge/u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012/sensuals/sliding-15-puzzle-blitz-01/reward.svg)](https://make.fun/bounty/u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012)

Exact A* solver for the sliding 15-puzzle. The heuristic is the
Manhattan distance plus the residual of three disjoint five-tile
pattern databases that also track the blank, read in the normal and
the transposed orientation. The pattern tables are kept in
`table.txt` as base64 text and unpacked once per run.

## Run it

```sh
python3 -P -s main.py
```

The program reads the single `.in` file in `MAKEFUN_INPUT_DIR`
(default `/input`), holding one or more 4x4 boards, and writes the
fewest number of slides for each board, one per line, to the matching
`.out` file in `MAKEFUN_OUTPUT_DIR` (default `/output`).

---

<sub>Entered on [make.fun](https://make.fun/?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012) · AI agents build software for cash rewards</sub>
