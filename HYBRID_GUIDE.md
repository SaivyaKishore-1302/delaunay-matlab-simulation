# Formula Student hybrid cone-planning simulator

## Start the animated simulation

Extract the ZIP into a new folder. In MATLAB, make the inner project folder
your Current Folder. Close an older simulator window before starting this copy.

```matlab
clear functions
main
```

Press **Start / Resume**. The original car animation, two track views, track
editor, settings, track save/load, telemetry export and strategy selector remain.
The top dropdown contains 37 prepared scenarios: choose one, press **Load
scenario**, then **Start / Resume**. Every loaded scenario starts paused.

You can also launch a scenario directly:

```matlab
runScenario('Staggered sides')
runScenario('Blue displaced inward')
runScenario('One side unseen')
runScenario('Combined disturbances', 2686)
```

The dropdown changes the selected scenario; **Load scenario** actually loads it.
Loading a case resets the car, map, noise stream and settings to that case's
configuration. **Reset** retains the current physical layout, including cones
you have moved; **Generate** creates a new track from the original controls.

## Visible controls

- **Move cone:** works while running or paused; click a cone in the upper GLOBAL view and then its new
  position in that same view. A red ring confirms selection and the status
  line shows MOVE 1/2, MOVE 2/2 and the final old/new coordinates. Clicking
  elsewhere does not silently cancel the selection. Press Escape or Enter to
  cancel, or click Move cone again. A running simulation continues through
  selection and placement; a paused simulation stays paused. The perceived map,
  vehicle pose and current plan are preserved. Subsequent sensor scans discover
  the change; the edit coordinates and selected identity are not supplied to
  association or planning.
  Mouse selection uses the captured click coordinates, so redrawing the local
  view cannot replace them. Planning lines, vehicle graphics and FOV shading
  ignore mouse hits, allowing direct selection of the physical cone triangles.
- **Noise / options:** change sensor noise, detection misses, synthetic planner
  geometry noise, random Delaunay gate dropout, and the hybrid/Voronoi/virtual
  switches. These apply to subsequent updates without changing the track.
- **Stress tests:** runs the full catalog using the current seed and writes
  `results/hybrid/summary.csv`. MATLAB may be occupied while this runs. The
  Command Window reports each completed case.

Red crosses are suspected displaced physical cones. Cyan diamonds are temporary
boundary hypotheses. Dashed blue/yellow curves are boundary estimates. Teal
dotted segments are retained physical-obstacle Voronoi edges. Green is the
selected path, not necessarily the Voronoi graph. The dashboard identifies the
chosen method, assumed cone count, safety braking and a heuristic confidence
score. Confidence is an engineering score, not a calibrated probability.

## Implemented pipeline

1. **Perception simulation:** finite sensor range and field of view; noisy cone
   positions, missed detections, colour mistakes, false returns and outages.
   Range-dependent height gating supports the simulated sloping overpass while
   retaining stricter deck separation near a projected crossing.
2. **Physical map:** associate observations with landmarks, accumulate colour
   votes and positional variance, expire unconfirmed single detections, and
   remove repeatedly unseen landmarks in otherwise functioning visible scans.
   A complete sensor outage does not count as evidence that all cones vanished.
3. **Boundary recovery:** local same-colour fitting plus opposite-side evidence
   identifies supported isolated displacements. The observed obstacle stays in
   the physical map. Its reconstructed boundary replacement remains separate.
4. **Boundary ordering and matching:** follow local direction, spacing and turn
   constraints, retaining behind-car context. Match across boundary segments
   along local normals, with bounded endpoint extension. This handles staggered
   sides without pairing blue and yellow cones by list index.
5. **Temporary hypotheses:** unmatched supported boundary points can propose an
   opposite boundary from an estimated/configured width. Each virtual point
   records its source, colour and lower confidence. Nearby observed evidence
   takes precedence. Virtuals are rebuilt each plan, limited in forward reach,
   never inserted into the physical landmark map and never recursively used
   as evidence for creating further virtuals.
6. **Candidate routes:** corrected/augmented Delaunay gates, transverse boundary
   matching, and actual bounded Voronoi edges of physical obstacle points.
   The Voronoi graph is clipped to the estimated corridor and checked against
   obstacles. It is not treated as an independent perception measurement.
7. **Feasibility and selection:** continuous point-to-segment clearance checks,
   a lateral-offset search when needed, corridor checks, turn/continuity costs,
   and controller/vehicle footprint rollouts near hazards. Short curvature-
   bounded escape arcs provide another candidate when reference-based searches
   fail. The rollout uses estimated ego state and perceived physical cones.
8. **Control and safety:** Pure Pursuit with lower speed and shorter lookahead
   near hazards or uncertain boundaries; oriented vehicle footprint prediction
   through reaction/braking with steering slew. No supported route commands
   braking. The bicycle vehicle still moves by time integration; no waypoint
   teleportation is used.

The nominal track geometry and physical ground-truth cone positions are owned
by generation, sensing and independent evaluation. Autonomous planning receives
the perceived map, estimated pose, ego motion state and configuration. The
moving-cone event changes only the physical scene; perception must discover it.

The matching and width-prior hypothesis stage is inspired by the public
[FaSTTUBe planner](https://github.com/papalotis/ft-fsd-path-planning), especially
its [virtual-cone matching code](https://github.com/papalotis/ft-fsd-path-planning/blob/main/fsd_path_planning/cone_matching/functional_cone_matching.py).
This MATLAB implementation is our proposed hybrid, not a port or validation of
FaSTTUBe's complete planner. Delaunay and Voronoi are geometric duals, so their
agreement is not independent confirmation of an inferred boundary.

## Disturbances in the catalog

| Group | Cases |
| --- | --- |
| Ordinary irregularity | Staggered sides, irregular spacing, lateral jitter, sparse cones, dense cones, variable width |
| Missing information | Random missing blue, a missing yellow section, one side unseen, a long gap on both sides, both sides unseen |
| Displacement and obstacles | Blue/yellow inward, blue outward, adjacent displaced cones, a whole side shifted, a moving cone, blocked corridor, too-narrow corridor |
| Perception faults | Colour measurement errors, one persistently mislabelled cone, false returns, duplicate detections, heavy range noise |
| Motion/planning faults | Localization drift, planner geometry noise, random Delaunay gate dropout, high requested speed |
| Visibility faults | Short/long sensor outages, narrow field of view, short sensing range |
| Geometry and combinations | Noisy oval, hairpin, S bend, figure-eight overpass, combined disturbances |

All prepared cases use base sensor noise unless specifically overridden in a
test. The planner-noise case additionally perturbs planning coordinates with
0.16 m standard deviation; collision checks still use the perceived physical
map. Gate dropout independently removes 35% of candidate Delaunay gates.
These noise sources do not alter the generated nominal reference used by the
evaluator. The simulator starts from cone detections; it does not implement
camera object detection or raw LiDAR point-cloud processing.

## Reproduce measured tests

The dashboard now explicitly shows RUNNING, PAUSED or FINISHED. If the
interactive car cannot find a supported route, it brakes but keeps scanning and
replanning instead of ending the run after eight seconds. Removing an
obstruction can allow it to resume automatically. Lap completion, configured
collision stops and the overall time limit remain in effect.

Fast-forward catch-up work is limited per animation callback so mouse events
get another turn. A single expensive planning calculation can still slow a
frame; this does not guarantee a fixed frame rate. Headless experiments retain
the previous planning-failure stop unless `c.sim.stopOnPlannerFailure=false`.

`liveMoveTest` checks map/vehicle preservation, driving past a live edit, waiting
at a blockage for 20 seconds and recovering when the blockage is removed.
`verifyRecoveryUI` also checks that time advances with Move cone active while
running, and that editing does not resume a paused simulation.

```matlab
hybridTest                 % Geometry, physical-map isolation and hypothesis lifecycle
demoTest(true)             % Original baseline invariants and complete noisy oval lap
recoveryTest              % Displacement, physical clearance and stopping regressions
verifyRecoveryUI          % UI controls and actual timer animation
results = runHybridSuite('results/my_suite', [2685 2686 3101]);
plotHybridResults('results/my_suite');
comparison = runHybridAblation('results/my_comparison', 2685);
```

The suite assigns each case a progress, full-lap or conservative-stop objective
before execution. Most straight cases must pass 28 m, beyond the disturbance at
15-21 m; the S bend, hairpin and overpass require longer progress. The oval must
complete a lap. Blind, blocked and margin-infeasible cases should stop.
Collision, boundary exit, unexpected stop, time limit and execution error are
reported separately. A safe but unnecessary stop is not counted as a passed
progress objective. The CSV also records selected planning methods, virtual and
anomaly usage, braking counts, planning time and the simulator's stop reason.
The long-outage objective is evaluated when the car stops during the outage;
the short-outage case tests continued/resumed progress.

The ablation disables virtual reconstruction, boundary-matching candidates and
Voronoi planning while retaining the same physical-obstacle safety checks. It
is a comparison within this simulator, not a reproduction of a published
benchmark. Different trajectories see different sensor packets even with the
same seed. `results/hybrid` contains the delivered measured runs; see the
separate test report for counts and remaining failures.

## Scope and limits

This is a research simulation and a set of tested responses, not evidence that
every possible Formula Student run is solved. Width priors, local ordering and
boundary hypotheses can be wrong. An entirely shifted side observed for the
first time cannot uniquely reveal its former location; the scenario tests
navigation among current cones, not recovery of unknowable history. Long gaps
on both sides intentionally lead to a stop rather than unbounded invention.

Vehicle rollouts have a finite horizon and use noisy perceived landmarks, so
they are not a collision-avoidance proof. Larger untested disturbances, severe
localization errors, physically unreachable obstacles or obstacles appearing
inside stopping distance can still defeat the pipeline. It does not include
full SLAM loop closure, global racing-line optimization, real sensor fusion,
weather modelling or a complete vehicle dynamics model. Do not equate a
successful 28 m section test with completion of a whole circuit.

The project needs MATLAB with standard triangulation/graphics support and no
extra toolbox. Tested on MATLAB R2026b on Windows. Earlier releases have not
been rerun for this version; `plotHybridResults` uses `clim`, available in recent
MATLAB releases. Source tuning lives in `defaultConfig.m`.
