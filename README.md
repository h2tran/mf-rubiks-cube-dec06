# RubiKSDec06

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/h2tran/mf-rubiks-cube-dec06/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/h2tran/mf-rubiks-cube-dec06/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

A fresh Kociemba two-phase solver for the make.fun Rubik's Cube solver bounty
(`rubiks-cube-solver-01-run-20261206`). One Node 22 program (`main.ts`) solves
all 10 scrambled 3×3 cubes in a single run.

## How it works

- **Cubie model** — corners (permutation + orientation) and edges
  (permutation + orientation), with all 18 moves built by composing the six
  quarter-turn move cubes.
- **Phase 1** reaches the subgroup H (all corners and edges oriented, E-slice
  edges in the slice) with an iterative-deepening DFS guided by joint pruning
  tables (corner-twist + slice, edge-flip + slice).
- **Phase 2** solves inside H using only U, D, R2, L2, F2, B2, guided by
  joint pruning tables (corner-permutation + slice-permutation,
  edge-permutation + slice-permutation).
- All move tables and pruning tables are built at startup from first
  principles (permutation composition + BFS) — nothing large is shipped, so
  the repo stays far under the 1 MiB cap.
- **Deterministic** — the search is cut off by a fixed node budget, never by
  the wall clock, so two runs produce byte-identical solutions. Several
  phase-1 solutions are sampled per cube (with a deterministically shuffled
  move order for diversity) and the shortest total is kept.

## Practice-set result

Graded locally with the kit (`grade-local --driver process`): **640,600**
(house baseline two-phase 1.0.0: 585,405), all 10 instances answered, ~2.8 s
per execution of the 60 s budget. Solutions run 19–21 moves on the practice
set.

## Run locally

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=<kit>/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

`MAKEFUN_DEBUG=1` prints per-cube move counts and node usage to stderr.
