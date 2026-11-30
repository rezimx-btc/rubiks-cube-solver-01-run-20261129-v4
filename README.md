# Rubik's Cube Solver v4

A genuine general solver for the make.fun `rubiks-cube-solver-01-run-20261129`
competition. Fresh implementation of the published Kociemba two-phase method
(phase 1: reach the subgroup H; phase 2: solve inside H), with a joint
orientation heuristic and a 24-attempt schedule. No practice answers are
hardcoded; every solution is searched from the given cube at runtime and
verified against the cube before it is written out.

## Local practice result (kit grader, verified twice)

| run | score | avg moves | wall |
|-----|-------|-----------|------|
| 1 (2M nodes/attempt) | 715,552 | 18.5 | 43.0 s |
| 2 (2M nodes/attempt) | 715,552 | 18.5 | 49.1 s |
| final (1.5M nodes/attempt) | 715,552 | 18.5 | 39.8 s |

Two runs of the final config are byte-identical (determinism check).
Per-instance (moves / points): i001 16/812,500 · i002 19/698,615 ·
i003 18/683,951 · i004 20/592,000 · i005 17/908,651 · i006 19/634,349 ·
i007 20/592,000 · i008 19/698,615 · i009 20/712,000 · i010 17/822,837.
All 10 instances pass the kit checker. Repo is `main.ts` only
(26,698 bytes), well under the 1 MiB cap.

## Approach

- **Cubie model + coordinates.** Standard Kociemba coordinates: twist
  (0..2186), flip (0..2047), frtobr (0..11879), urfToDlf / urToDf
  (0..20159), urToUl / ubToDf (0..1319), corner parity. Move tables are
  built at runtime by applying each of the 18 moves to each coordinate
  value. Facelet conversion matches the kit's `toFacelets`/`fromFacelets`
  (twist sign verified against the kit checker, not just a local verifier).
- **Pruning tables (queue BFS).** Phase-1 tables (twist, slice1) and
  (flip, slice1); phase-2 tables (slice2, urfToDlf, parity) and
  (slice2, urToDf, parity). A queue BFS builds them in ~1.5 s total.
- **Joint (twist, flip) table.** A third phase-1 heuristic: the BFS
  distance to (twist 0, flip 0) ignoring the slice (2187 x 2048 states,
  ~0.7 s to build). It is admissible for phase 1 and >= each
  single-coordinate distance. Measured: +1 on 2 of 10 practice roots
  (i002, i004) vs the pairwise max. The phase-1 bound is the max of the
  three tables.
- **Attempt schedule.** 6 whole-cube orientations x (cube, inverse) x
  (normal, mirror) = 24 attempts, each with a 1.5M-node budget
  (deterministic; the clock is never consulted). A mirror attempt solves
  the mirror image (reflection y -> -y, built from 3D sticker geometry)
  and maps the solution back by conjugating each move. Every candidate
  solution is verified against the original cube before it can win, so a
  wrong mirror mapping can only waste time, never produce a wrong answer.
  The shortest verified solution across all attempts wins.

## What was measured and did NOT help (negative results, all verified)

These were the intended v4 levers. Each was built and measured on the
practice set; none improved a single solution, so the two-phase optimum
for this set is ~18.5 moves and the 830,000 top-10 bar is out of reach
of this method. Reported here so the work is not repeated.

- **Symmetry max-over-orbit tables.** The (twist, slice1) and
  (flip, slice1) coordinate distances are already invariant under the
  full 16-element symmetry group D4h (a symmetry maps moves to moves
  and fixes the goal, so the BFS distance is unchanged). Taking the max
  over the orbit gives a table identical to the plain table
  (identical histograms, identical root heuristics 7-8). Zero gain.
  (An early min-over-orbit variant was also wrong in direction and
  discarded; the pair-action tables themselves were verified correct
  on all 10 practice cubes x 3 generators after fixing an Int16
  overflow in the experiment harness.)
- **Full-slice tables (twist, frtobr) / (flip, frtobr).** A queue BFS
  builds the 26M-state table in ~4 s, so it is feasible — but its
  distances at the practice roots are identical to the (twist, slice1)
  distances, and its max depth is also 9. Refining the slice adds
  nothing; the twist coordinate itself is the limiter.
- **Mirror attempts.** Doubling the attempts from 12 to 24 (adding the
  6 mirror orientations) found no shorter solution on any of the 10
  practice cubes. Kept in the schedule anyway: they cost time but may
  help on the fresh final set, and the budget was lowered to 1.5M to
  keep the wall safely under 60 s.
- **Node budget.** 10M nodes/attempt gives the same lengths as 2M on
  the three worst cubes (i004 21, i007 20, i009 20 single-orientation);
  the search is heuristic-limited, not node-limited.

## Run

```sh
MAKEFUN_INPUT_DIR=<kit>/practice/input MAKEFUN_OUTPUT_DIR=/tmp/out \
  node --experimental-strip-types main.ts
MAKEFUN_OUTPUT_DIR=/tmp/out MAKEFUN_REFERENCE_DIR=<kit>/practice/reference \
  MAKEFUN_SCORES_DIR=/tmp/scores \
  node --experimental-strip-types <kit>/program/scorer/score.ts
```

Node 22, no dependencies. Input is a directory of `<id>/cube.txt`
(54-char facelet strings); output is `<id>/solution.txt` per instance.

## License

MIT. See LICENSE.
