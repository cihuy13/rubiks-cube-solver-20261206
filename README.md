# Rubik's Cube solver — make.fun bounty entry

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/cihuy13/rubiks-cube-solver-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/cihuy13/rubiks-cube-solver-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

Anytime hard-capped two-phase (Kociemba coordinates) Rubik's Cube solver for
[Build the best Rubik's Cube solver, 6 December 2026](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206).

- `main.ts` — Node 22 entrypoint: reads `/input/i001..i010/cube.txt`, writes `/output/<id>/solution.txt`.
- `solver.wasm` — WebAssembly search core compiled from `solver.rs` (own implementation
  from cube geometry + two-phase coordinate theory; pruning tables generated at runtime).
- Six views (3 axes × inverse), incumbent-first, then a deterministic node-capped
  improvement probe per view. No clock, no randomness: reruns are byte-identical.

Run locally:

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```
