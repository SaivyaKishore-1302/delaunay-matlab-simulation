# Formula Student Delaunay research simulator

## Hybrid simulation update

**Live editing update:** Move cone now works while running, preserving the map
and vehicle state. Interactive planning waits keep scanning instead of ending
the run after eight seconds. The dashboard distinguishes RUNNING, PAUSED and
FINISHED. See `HYBRID_GUIDE.md` and `verification/live_move_validation.txt`.

This version adds boundary matching and temporary assumed cones, corrected
Delaunay planning, actual corridor-clipped Voronoi routes, controller rollout
checks and 37 noisy scenario presets. Start with `main` or
`runScenario('Staggered sides')`. Visible **Load scenario**, **Move cone** and
**Noise / options** controls are available in the original animated UI.

Read **[HYBRID_GUIDE.md](HYBRID_GUIDE.md)** for current run instructions,
architecture, test objectives and limitations. Measured release results are
in `results/hybrid/summary.csv` and `verification/release_validation.txt`.
The recovery-only guide and numerical results below describe the earlier
version and are retained as history, not the current hybrid acceptance report.

**Updated 31 October 2026:** displaced-cone detection, virtual nominal boundary
cones, corrected Delaunay planning and physical-obstacle avoidance are integrated
into the original animated simulator. See [RECOVERY_GUIDE.md](RECOVERY_GUIDE.md).
For a ready-made displaced-cone example, run `runDisplacedDemo` and press Start.

Open this folder in **MATLAB R2021a or newer**, set it as the Current Folder,
and run:

```matlab
main
```

Press **Start / Resume**. The default is a closed oval, unknown cone positions,
noisy range-limited observations, a landmark memory, and strategy 3. It starts
paused so you can inspect the layers and controls. No add-on toolbox is required.
`delaunayTriangulation`, triangulation point queries, PCHIP, figures, UI controls,
timers, and `RandStream` are MATLAB functionality. No Python is required to run
the application.

## Verification status

The updated project was executed in MATLAB R2026b on Windows. `demoTest(true)`
passed, including a complete default noisy oval lap with zero cone collisions
and zero boundary violations. `recoveryTest` passed detection, rigid-transform,
clean-curve, avoidance and blocked-corridor assertions. Original UI callbacks
were exercised by `verifyRecoveryUI`. Measured logs and a UI capture are in
`verification/updated_validation.txt` and `verification/updated_ui.png`.
The original Python-only validation material is retained as historical context.

Run these checks first:

```matlab
report = demoTest;       % Parse every .m file, unit invariants, 8-second smoke run
report = demoTest(true); % Also assert a complete default lap without collisions
```

To run without the UI:

```matlab
c = defaultConfig;
[result, state] = runHeadless(c);
disp(result)
exportResults(state, fullfile(pwd, 'results', 'my_run'))
```

## What the planner is allowed to know

The environment owns true cones, generation controls, reference samples, widths,
and elevations. The start pose is provided once as a normal simulation initial
condition; the landmark map starts empty. True cones are visible in the **global
debug view**, which is explicitly outside the autonomy pipeline.

The sensor emits only **vehicle-frame measured XY, measured colour, measurement
sigma, and height/deck**. There are no true cone IDs. Mapping transforms these
measurements using estimated odometry and performs nearest-neighbour association,
measurement-variance fusion, bounded colour voting, duplicate merging, retention
limits, and expiry. The planner receives map estimates, estimated pose, current
height, planner settings, and its previous computed path. It has no environment
or evaluator input. Vehicle localization error and cone measurement error have
separate random streams and controls.

The evaluator can inspect the hidden reference. Its results are displayed and
logged; they do not select gates, routes, lookahead targets, steering, or speed.
The environment's surface query uses physical XY and previous physical height
to select an overpass deck; it does not consume evaluation results or return
reference XY to the planner or controller. Height is an idealised measured state.

## Controls and tracks

- Track dropdown: Oval, Figure eight, Technical, High speed, Random, Hairpin,
  or Custom. Choose **Generate** to create a layout.
- **Draw / edit** opens the current track's control polygon. Click to add, drag
  to move, right-click near a point to remove. Clear starts a blank drawing.
  Done fits piecewise cubic curves and validates the boundaries. Invalid edits
  preserve the previous track and show an error.
- **Settings** opens tabs for width, spacing, exact cone target, scale, corner
  sharpness, open/closed topology, varying widths, missing boundary cones,
  sensing, noise, map retention, localization, edge filters, graph search,
  controller, vehicle, and timing. Applying settings regenerates and resets.
  A cone target overrides spacing and may be reduced by missing-cone settings
  and seam overlap prevention. It is a requested target rather than a promise
  to place overlapping cones.
- Open tracks follow the control points once and stop at the observed endpoint.
  The default generated open tracks use approximately three quarters of their
  closed control polygon. Draw a custom open track for deliberate endpoints.
- **Track files** menu saves and reloads the generated layout and generation
  settings as MAT files.
- **Layers** menu switches raw edges, accepted/rejected edges, midpoint
  candidates, raw/smoothed paths, FOV, trajectory, reference, and rotating view.
- The grey dotted reference is labelled **evaluation only** when shown.
- **Single step** executes one integration timestep. Animation speed changes
  the number of fixed timesteps per UI update, never the vehicle equations.
- Parameter changes affecting sensor mode reset the map and simulation.
  Strategy changes apply at the next planning tick.

All lengths are metres, speed is metres per second, and internal angles and
Settings angles are radians. Telemetry angles are displayed in degrees.

## Figure-eight crossing model

A flat self-crossing figure eight is not an unambiguous cone corridor. This
project models its crossing as an **idealised overpass** with a four-metre
height separation. Both views remain 2D. Cone observations and retained map
landmarks are filtered by deck height, which prevents an edge from joining the
two crossing corridors. The car follows 2D bicycle kinematics; vertical vehicle
dynamics, slope forces, and camera occlusion are not simulated. This is an
explicit modelling assumption, not evidence that Delaunay solves arbitrary
planar intersections. Other same-deck self-intersections are rejected.

## Perception modes and uncertainty

**Perfect:** exact coordinates and colours for visible cones only, no memory.
**Noisy:** independent noisy detections for the current scan, no memory.
**Memory:** noisy measurements fused into a persistent local landmark map.

Defaults: 15 m, 120 degrees, 10 Hz; positional standard deviation
`0.06 + 0.006 * distance` metres; 3% misses; 99% correct classification. The
sensor does not simulate images, YOLO, occlusion, or LiDAR. False detections
are uniformly distributed by area inside the sensor sector. `falseRate` is
the expected number per scan (integer part plus a Bernoulli fractional part),
not a probability per real cone. Scheduled outages are set by start time and
duration. A zero-localization-error default uses exact odometry increments,
not the true reference path. Nonzero localization walks expose drift directly.

## Strategies and graph construction

1. **Basic:** keep every opposite-colour Delaunay edge and order midpoint
   candidates by forward coordinate. This intentionally weak ordering can fail
   on turns. Large ordering gaps are reported as invalid.
2. **Geometry filtered:** edge-length, expected-width, and heading constraints,
   followed by the same basic forward ordering. Filter switches are configurable.
3. **Gate graph:** candidate gates become graph vertices; two gates connect only
   when they share one actual Delaunay triangle. Beam search scores route length,
   turns, width consistency, and previous-path continuity. It rejects reverse
   travel relative to colour-derived orientation, duplicate gates, long gaps,
   sharp route turns, and observed boundary crossings. Similarly scored divergent
   routes produce an explicit ambiguous state and braking.

Blue is the **left** boundary and yellow the **right** boundary in the direction
of travel. This is a track convention the planner knows, not a hidden map. Width
is an approximate prior, and can be deliberately set incorrectly for experiments.
Same-colour short Delaunay edges serve as **inferred** local boundaries. They are
not guaranteed to be physical boundaries under misclassification or false detections;
failure logs and the true-reference evaluator expose such mistakes.

Green gates are the route-selected edges. Purple dotted edges are opposite-colour
candidates. Grey edges are raw triangulation; red dashed edges are unselected
edges, including same-colour edges. Orange dashed paths show the ordered raw
midpoints. Green paths show accepted interpolation or the raw fallback. The local
title states when smoothing was rejected. Invalid planner output is shown for
diagnosis, but the controller brakes rather than using it.

PCHIP interpolates the ordered route by arc length. Validation rejects a spline
that deviates more than 0.3 m from the raw route, crosses an inferred boundary,
or leaves the union of observed triangles traversed by the raw path. Smoothing
never repairs ordering. Sparse wrong observations can still fool any strategy;
unknown boundaries cannot be certified safe from observations alone.

## Vehicle and failure handling

The car uses a midpoint-integrated kinematic bicycle model with speed,
acceleration/braking, steering saturation, and steering slew limits. Pure Pursuit
selects a target by arc length from the closest **computed-path** projection.
It reduces target speed for estimated path curvature and available stopping
distance. A stale, invalid, missing, backward, or nearly exhausted path triggers
braking. No motion teleports to a waypoint and no hidden centreline is substituted.

After prolonged inability to plan (at least 8 seconds, extended for a scheduled
outage), the simulation records a stopped failure. A short dropout can recover.
The physical car may leave the track while braking after a serious failure;
evaluation records that outcome rather than clamping its position.

## Reproducible comparisons

```matlab
c = defaultConfig;
[paired, replay] = compareStrategies(c);
```

This first records a strategy-3 closed-loop run, then replays the **same map and
pose snapshots** through all three strategies, with each strategy retaining only
its own previous path. It exports per-frame planning validity, reconstruction
error, gate count, computation time, and a comparison figure. No strategy-specific
lap rate is inferred from this replay: only the recording driver moved the car.
The replay distribution is therefore conditioned on the graph driver's route.
Save or supply a different frame sequence to test other observation distributions.

For independent closed-loop evaluation:

```matlab
% 16 named scenarios x 3 strategies, one seed, without sensitivity sweeps:
results = runExperiments(c, fullfile(pwd,'results','quick'), 2685, false);
% Multiple seeds, plus noise/range/missing-detection sweeps:
results = runExperiments(c, fullfile(pwd,'results','full'), 2685:2687, true);
```

The 16 scenarios include perfect sensing, sigma 0.1/0.3 m, 10%/30% misses,
5% colour errors, 8 m visibility, hairpin, irregular spacing, combined errors,
missing blue/yellow cones, closely spaced cones, varying widths, a scheduled
outage, and false positives. Sweeps isolate one parameter from the base config;
the remaining base errors stay enabled. Execution can take several minutes or
more. Each completed trial is checkpointed. The GUI Stress tests button runs
the 16-scenario version. The supplied seed controls generation and errors.

Closed-loop strategies receive independent sensor scans at their own poses;
equal seeds do **not** make those observations identical after trajectories
diverge. Use paired replay when identical inputs are required. Planning time is
wall-clock compute time, not simulation time, and depends on the host machine.

## Metrics, exports, and interpretation

`exportResults` writes a MATLAB structure, summary CSV, and per-planning-tick
telemetry CSV. Stress runs write experiment CSV/MAT checkpoints and PNG/FIG
graphs; sensitivity graphs appear when sweeps are enabled. Comparison writes
paired replay MAT/CSV and PNG/FIG graphs.

- Path errors use **uniform 0.25 m path samples projected to reference line
  segments**, never unrelated waypoint indices. Repeated replans are represented
  in the aggregate, so error is weighted by observed planned path length.
- Reconstruction errors are reported only for valid generated paths. Invalid
  frames are NaN, with validity rate reported separately. Never interpret a low
  error from a strategy that rarely produces a route as overall reliability.
- Driving CTE is distance from vehicle centre to a local reference segment.
  A continuity-constrained reference window handles closed seams and crossings.
  Average CTE is sampled at planning ticks.
- Cone collision events use a swept rectangular vehicle footprint and 0.16 m
  cone radius. Each distinct cone is counted once. Boundary violation events
  count outside-entry transitions using all four vehicle corners.
- A gate is evaluated with a **spatial validity proxy**: endpoints bracket the
  nearby reference normal, midpoint distance is under one quarter nominal width,
  and endpoint offsets are plausible. This is labelled `validGateRate`; it is
  not a claim of exact landmark correspondence under severe noise.
- A closed lap requires continuous reference progress through one full circuit.
  Open-course completion requires reaching the end. `success` additionally
  requires zero cone collisions and zero boundary events. `lapComplete` remains
  separate so partial or unsafe completions are visible.

This simulator evaluates local cone geometry and path following. It is not a
SLAM implementation, a dynamics-valid race car simulator, a global optimal
planner, or proof that a generated path is safe on an actual car.

## Source map

| Responsibility | Files |
| --- | --- |
| Entry/UI | main, simulationSettings, visualizeSimulation, trackEditor |
| Track environment | generateTrack, generateCones, validateTrack, environmentElevation |
| Perception/map | simulateSensor, updateConeMap |
| Planning | planPath, computeDelaunay, filterDelaunayEdges, generateMidpoints, reconstructCentreline, smoothPath |
| Control/motion | purePursuitController, updateVehicle |
| Engine | initializeSimulation, stepSimulation, runHeadless, defaultConfig |
| Evaluation | evaluatePerformance, summarizeRun, exportResults |
| Research | compareStrategies, runExperiments, plotExperimentResults |
| Utilities/tests | toLocal, toWorld, wrapAngle, projectPolyline, segmentsCross, demoTest |

Source is licensed under the included MIT License. No external geometry library
is used in the MATLAB simulation.
