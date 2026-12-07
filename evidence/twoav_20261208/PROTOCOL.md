# Two self-driving cars, hand-shake vs. none: protocol fixed before the first run (2026-12-08)

Basis: the stratum "two self-driving cars" in section 2 of `docs/prereg/B4M4_PREREG_20261118.md`. It was pre-registered but not run with the locked comparison.
Nature: a rerun made **after** the headline result was published, not the original pre-registered execution. Host simulation only; QNX is not involved.

## Simulator
`b4m4_sim/` (see its README). Before this run the same tree reproduced the published headline rows. Only a runner that builds two-car settings was added; no simulation rule was changed. Geometry registry as in the headline.

## Arms (both cars self-driving; the map is on in every arm)
| arm | meaning |
|---|---|
| H | both hand-shake, this project's rule |
| N_tie | no hand-shake, this project's rule with its tie-break (5) |
| N_random | no hand-shake, both back off at random |
| N_always | no hand-shake, both always yield |
| N_never | no hand-shake, both never yield |

## Grid
M1: main / r600 / recocc; M2: main / r600 / lane330 / slope56; M3: main / r600. Clearance 50 / 70 / 100 cm, occupancy 0 / 0.3, alley variants, open-road speed 30 / 100 / 150 cm/s. 200 trials per setting; the seed depends only on the trial and the scene, so arms are paired trial by trial.

## Reading rules (main reading at 50 cm; 70 and 100 cm listed separately, never averaged in)
1. Primary: take-over share. If H and the yielding N arms are all near 0 (difference under 0.5 percentage points), write "the hand-shake did not lower the take-over rate".
2. Secondary: time until both cars are through. Only trials that both arms finished; report the median of the per-trial differences, the shares where H is faster / slower / equal, and the number of unpaired trials. No pooled medians.
3. Also report: time to clear the conflict, reversing distance of both cars, failed space claims, closest lateral distance.
4. Time claim: only if the per-trial median is below 0 and H is faster in more than half of the trials against all three yielding N arms may it be written that the hand-shake gets two cars through sooner.
5. Any collision or rule-breach count in H: no benefit claim at all.
6. All arms and all three clearances are listed, whatever they show.

## Deviations from the pre-registration
- The hand-shake model is the one in this tree, an earlier version, not the later frame rules.
- The other-car width variants (hw200, hw220) have no effect when both cars are ours and were dropped.
- N_always was added as a fairer baseline.
- "Time from meeting to decision" is not an output of the program and is not reported. The closest-distance column shows -1 in some arms; its meaning was not established, so it is not quoted.
- Hand-shake messages are assumed lossless and immediate.
