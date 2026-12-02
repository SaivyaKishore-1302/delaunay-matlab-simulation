# Displaced-cone recovery in the original simulator

## Run

1. Extract this ZIP into a **new folder**. Keep your old project as a backup.
2. In MATLAB, open the extracted `FS_Delaunay_MATLAB` folder as Current Folder.
   If another copy of this simulator is already open, close its simulator window
   and run `clear functions` so MATLAB reloads these updated functions.
3. Type `main` in the Command Window, then press **Start / Resume**.
4. For an immediate displacement example, close that simulator window and type
   `runDisplacedDemo`, then press **Start / Resume**. This uses the same original
   UI and animated car on a straight course with one blue cone moved from
   approximately (18,2) to (18,0.6) metres. Observations arrive locally, using
   Memory mode with noise disabled to make the demonstration repeatable.

No extra toolbox is required. The source targets MATLAB R2021a or later;
execution and graphics were verified on R2026b, not every earlier release.
Run from a writable folder if you want to save test outputs or telemetry.

## Move a cone yourself

Choose **Cone recovery > Move physical cone (two clicks in GLOBAL view)**.
The simulation pauses. Click near a physical cone in the upper GLOBAL axes,
then click its new location in those same axes. Press Enter to cancel.
Press Start / Resume to continue. The sensor reacquires the modified scene;
the selected cone index and its old position are not passed to the planner.
The operation clears stale mapped landmarks and the old plan, while retaining
the vehicle's current position and trajectory. Reset retains the moved layout;
Generate creates a fresh nominal track. Move cones while the car is well away
to give it room to react. The original Draw / edit feature edits track geometry.

Red crosses mark suspected displaced physical cones. Cyan diamonds mark their
virtual nominal boundary replacements. Green is the final path. The dashboard
reports anomaly count, virtual count and safety braking. These layers update
only after the car has observed enough nearby cones. The new menu can toggle
boundary recovery for comparison; physical avoidance remains active.

## What changed

`recoverBoundaryCones` fits a local quadratic in a same-colour neighbour PCA
frame. It requires at least four same-colour neighbours, bracketing support,
a low fit residual, and an independently fitted opposite boundary consistent
with the configured track width. It does not sort a closed circuit by global X.
The default displacement threshold is 0.75 m. Unsupported endpoints and ambiguous
corners are left alone. Virtual positions replace suspect landmarks only in
the planning boundary; the physical landmark map is never overwritten.

`planPath` retains extra observations behind the car for fitting, rebuilds the
Delaunay triangulation from corrected boundary points, then uses the original
edge filters, gate graph and smoothing. `plan.rawTri` retains the uncorrected
triangulation for inspection. `plan.recovery` exposes physical and corrected
points, anomaly flags, residuals and virtual positions in the planning frame.
Neither reconstruction nor control receives nominal generated track geometry.

`avoidPhysicalCones` checks continuous route segments AND the approach from the
car to the first gate against physical cones. When necessary it searches a
lateral offset lattice, with a vehicle-width clearance and tracking allowance.
Virtual cones are excluded from the obstacle list. Avoidance paths use a shorter
Pure Pursuit lookahead and a 1.5 m/s speed cap. No feasible offset means braking.
`physicalSafetyControl` additionally predicts the oriented rectangular vehicle
footprint through a reaction interval and braking, including steering slew.
It checks perceived physical obstacles at each integration step. Original
ground-truth collision evaluation remains separate from autonomous control.

The original timer animation, vehicle patch, settings, track editor, local and
global views, track save/load, comparison, experiment and export controls remain.
`main` still works without arguments; `main(config,track)` supports prepared scenes.
Explicit text and control colours keep the original white UI readable under a
dark MATLAB theme.

## Reproduce the checks

```matlab
baseline = demoTest(true);
recovery = recoveryTest;
verifyRecoveryUI;
```

Measured in MATLAB R2026b, default seed 2685:

| Case | Result |
| --- | --- |
| Original default noisy oval | Complete lap, 136.14 m, 44.98 s, zero collisions, zero boundary violations |
| Single displaced cone, deterministic local Memory perception | Detected, reconstructed and passed; 24.76 m driven in the 28.02 s test, zero collisions or boundary violations |
| Single displaced cone, default noisy Memory perception | Passed obstacle; 30.12 m driven in 28.02 s, zero collisions or boundary violations |
| Three-cone blocked corridor | Stopped before obstacle, zero collisions or boundary violations |
| Rotated and reordered observations | Same single anomaly and reconstructed nominal position |
| Clean oval, hairpin and figure-eight sampled neighbourhoods | No false anomaly in these test scenes |
| Original UI | Two axes, vehicle graphics, Single step, Reset and recovery toggle checked; screenshot retained |

The two 28-second displacement runs are obstacle-passing tests, not claims of
complete-course success. Their summaries report Time limit. The blocked test's
stop reason can be Observed route is too short because the original gate graph
already rejects the obstructed continuation.

## Tuning and limits

Recovery settings are in `defaultConfig.m`, under `c.planner.recovery`;
avoidance settings are under `c.planner.avoidance`. These additional nested
settings are configured in code rather than the original numeric Settings UI.
Vehicle dimensions set through Settings feed the avoidance clearance on reset.
Keep Memory mode for driving: Perfect and Noisy modes retain the original
scan-only map behaviour and can lose useful behind-car gate context.

This is a local research heuristic. It does not guarantee recovery with multiple
adjacent displaced cones, large missing sections, colour errors, uncertain
localization, abrupt width changes or very tight corners. It deliberately withholds
virtual cones without sufficient support. The offset search is neither a global
planner nor a proof of vehicle dynamic feasibility; the footprint predictor may
brake when a geometric route cannot be followed. Obstacles outside sensing or
introduced inside stopping distance can still cause contact. False and missing
cone recovery, global replanning and certified collision avoidance remain future
work. No standalone prototype replaces the original simulation.
