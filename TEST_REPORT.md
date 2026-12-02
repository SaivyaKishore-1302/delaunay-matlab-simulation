# Measured MATLAB hybrid test report

Runtime: MATLAB R2026b on Windows. These are simulator measurements, not real-car results.

- Scenarios: **37**; seeds: **2685, 2686, 3101**.
- Predeclared objectives passed: **111/111**.
- Collision-free runs: **111/111**.
- Runs with a boundary violation: **0**.
- Expected conservative stops: **15**.
- Complete noisy oval laps: **3**.

Most cases require passing a 28 m section, not a full circuit. Hairpin, S-bend
and overpass cases have longer progress goals. Blind, obstructed and margin-
infeasible cases have stop objectives. An unexpected safe stop is a failed
progress objective. The whole-side-shift case measures navigation among current
cones; it does not demonstrate recovery of an unobserved original boundary.

## Comparison within this simulator

The selected 12 cases use the same seed and physical safety checks. The baseline
disables reconstruction, boundary-matching alternatives and Voronoi planning.
It retains the shared controller and safety improvements; this is not a frozen
benchmark of the original uploaded ZIP.

| Mode | Objectives met |
| --- | --- |
| delaunay | 6/12 |
| hybrid | 12/12 |

## Remaining failed or unresolved runs

No failures against these finite test objectives. This does not establish universal robustness.

## Verification evidence

`hybridTest`, `demoTest(true)`, `recoveryTest` and `verifyRecoveryUI` were executed.
The checks cover transformed/staggered geometry, temporary hypothesis lifecycle,
physical-map isolation, actual Voronoi construction, original full-lap invariants,
displacement/clearance, and the visible UI controls and animation timer.

See `verification/release_validation.txt`, `verification/ablation_validation.txt`,
`results/hybrid/summary.csv`, `results/ablation/comparison.csv`, and the per-case
MAT files for measured evidence. Per-case files include actual trajectories,
final perceived planning state, physical cones and sampled histories.

Planning times in the CSV include host load and warmup. They are not a real-time
deadline guarantee. Sensor covariance, confidence, width and steering models
are approximate. The finite-horizon rollout and footprint checker are not a
formal collision-avoidance proof. Larger errors and unseen scenarios remain
unvalidated. Full instructions and scope are in `HYBRID_GUIDE.md`.

## Move-cone UI patch

The blocking `ginput` interaction was replaced with GLOBAL-view mouse callbacks,
pixel-based cone selection, a visible selected-cone ring, explicit instructions,
coordinate confirmation and cancellation. Real mouse interaction changed a
physical cone and the resumed simulation produced a valid plan. Activation,
Escape cancellation, Reset cancellation, callback restoration and the existing
UI checks passed. Evidence is in `verification/move_cone_mouse_test.json` and
`verification/move_cone_fix.txt`. This patch changes UI interaction only; the
111-run planning results above were retained without rerunning unchanged
planning algorithms.

## Live editing and planning-wait update — 1 November 2026

Move cone now preserves running/paused state, the entire perceived map, current
plan and ego state. The physical edit is discovered by subsequent sensor scans.
The interactive simulator keeps scanning/replanning during a blocked-route wait,
with explicit RUNNING/PAUSED/FINISHED status. Fast-forward catch-up work yields
between simulation steps after a per-callback time budget.

`liveMoveTest` passed: the screenshot-style edit at approximately x=14 m was
followed by more than 40 m total progress; a blocked vehicle remained active for
20 seconds and passed 25 m after the blockage was removed. Both runs recorded
zero collisions and boundary events. UI checks confirmed that the animation
clock advances with Move cone active, cancellation preserves running state and
paused editing stays paused. `demoTest(true)` also passed its full-lap checks.
See `verification/live_move_validation.txt` and `verification/live_move_results.mat`.
The earlier 111-case results remain historical evidence for the unchanged
planning algorithms; that complete suite was not rerun for this interaction patch.

## Click selection during animation

Mouse selection now reads the original event's HitObject and IntersectionPoint
directly, including releases whose WindowMouseData accessors are not listed by
`properties`/`isprop`. Planning, FOV and vehicle overlays ignore mouse hits;
physical blue/yellow cone artists remain pickable. A captured-event regression
checks selection after the local view redraws, placement, running state and map
preservation. A user-assisted live mouse test recorded multiple physical cone
changes with the simulation still advancing and a valid planning status.
Evidence: `verification/click_event_final.txt` and
`verification/click_while_running.json`.
