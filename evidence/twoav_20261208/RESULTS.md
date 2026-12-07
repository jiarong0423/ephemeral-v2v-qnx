# Two self-driving cars: results (2026-12-08, host simulation)

Run: `bash b4m4_sim/reproduce.sh twoav` (270,000 runs). Two runs gave identical output (`twoav_runs.csv` sha256 prefix `8c146c38dd45ba8b`). Rules fixed before the first run: `PROTOCOL.md`.

## The short answer
Every car that yields in some way gets through without a take-over. The hand-shake buys less reversing and an earlier exit, and **how much depends on how early the two cars are connected**.

## Two connection assumptions, 50 cm, 18,000 runs per arm
| | radio within 30 m (`report_radio30.txt`) | radio with no range limit (`report_main.txt`) |
|---|---|---|
| reversing, both cars, mean: hand-shake / three yielding habits | 5.41 m / 9.09-11.17 m | 1.07 m / 9.09-11.17 m |
| hand-shake sooner, per-trial median (against tie-break, random, always) | 2.0 / 23.4 / 1.1 s | 50.6 / 67.7 / 38.8 s |
| hand-shake sooner, mean | 33.8 / 42.1 / 29.4 s | 54.7 / 63.1 / 50.4 s |
| hand-shake faster / slower, share of trials | 52-61% / 7-31% | 72-82% / 5-11% |
| open alley M1, per-trial median | 16.0-30.2 s | 15.4-29.0 s |
| open alley M3, per-trial median | 17.7-84.4 s | 17.8-84.7 s |
| blind junction M2, per-trial median | 0.0 s | 87.8-90.0 s |
| take-over, every yielding arm | 0% | 0% |
| collisions, rule breaches, failed space claims | 0 | 0 |

- The pre-registration described a hand-shake **at the moment of meeting**. The 30 m column is the closer reading of that. The right-hand column is the run that was fixed in `PROTOCOL.md`; in it the cars are connected from the start.
- Letting the hand-shake start only once one car can see the other gives nearly the same numbers as the 30 m column (`report_sight.txt`).
- The large time gain at the blind junction therefore needs the cars to know about each other earlier than 30 m. With the 30 m radio that junction still sees less reversing (8.87 m against 11.57-13.01 m) but no median time gain.
- Against a car that never yields (38.6% take-over), the hand-shake removes the take-overs. On the trials both finished it is a few seconds slower: median +1.2 s (no range limit), +11.6 s (30 m).

## Clearance sensitivity
- 70 cm: nearly the same as 50 cm.
- 100 cm: per-trial medians shrink to 3.5-12.7 s (no range limit) and 0.1-2.0 s (30 m).

## Other exploratory runs (added after seeing the main result; 50 cm)
| condition | hand-shake sooner than the three yielding habits, per-trial median | file |
|---|---|---|
| sensor range 15 m, radio not limited | 53.2-63.5 s | `report_sense1500.txt` |
| sensor range 10 m, radio not limited | 53.6-59.2 s | `report_sense1000.txt` |
| 30% of hand-shake messages lost, radio not limited | 38.8-67.6 s | `report_loss30.txt` |
| every car sees through the blind junction, radio not limited | 34.2-87.3 s (blind junction alone: 2.9-100.8 s) | `report_xray.txt` |

Variants: `V2V_2AV_MEET=2` (30 m), `V2V_2AV_MEET=1` (on sight), `V2V_2AV_XRAY=1` (see through), set before `bash b4m4_sim/reproduce.sh twoav`.

## Limits (quote them with the numbers)
- Host simulation; no QNX, no real vehicle. Radio is ideal inside its range: no delay and no occlusion.
- In the model the hand-shake also shares which pull-off spaces are occupied.
- Both cars implement the same hand-shake; nothing is claimed against a car that does not take part.
- Earlier hand-shake model (J22B), not the later frame rules.
- The closest side-by-side distance of 49.9 cm at the 50 cm setting is inside the simulator's 0.5 cm numerical tolerance (10 runs of one M3 geometry), so it is not counted as a breach.
- M2 lane width 305 cm is a photo estimate.
