# Validation

## Current hybrid version

See `verification/release_validation.txt`, `results/hybrid/summary.csv`,
`HYBRID_GUIDE.md` and `TEST_REPORT.md` for the current measured release checks.
The sections below record the earlier recovery-only version's validation.

## Updated MATLAB verification, 31 October 2026

Executed in MATLAB R2026b on Windows. See `verification/updated_validation.txt`
and `RECOVERY_GUIDE.md` for the current results, scope and limitations.
`demoTest(true)`, `recoveryTest` and `verifyRecoveryUI` all passed.
The following sections describe the original project's earlier checks.

## Checks performed while authoring

- Structural source audit: every required module exists, each file's first
  function matches its filename, and autonomy modules do not read environment,
  true cones, or reference-track fields. This is a text-level check, **not a
  MATLAB parser**. Reproduce with `python verification/source_audit.py`.
- An independent Python/SciPy design probe exercises the same piecewise cubic
  track construction, offset boundaries, local cone sensing, map association,
  Delaunay gate graph, route scoring, pursuit steering, and bicycle integration.
  It checks preset boundary intersections and attempts perfect/noisy oval laps.
  Its source and machine-readable results are in `verification`.
- The numerical probe caught boundary overlaps in the original technical and
  hairpin control polygons. Enlarging these presets by 1.6 resolved the sampled
  overlaps for the default 4 m width. Both boundary tangents at the closed seam
  are also made identical.

## How to interpret the independent probe

The probe is a design sanity check, **not a run of the MATLAB project**. It uses
SciPy triangulation and NumPy random generators, so triangulation tie-breaks
and observation samples differ. It simplifies some map duplicate merging,
route ambiguity handling, smoothing corridor validation, and termination logic.
It does not validate MATLAB graphics, callbacks, timer scheduling, exact MATLAB
syntax, MATLAB cone-collision metrics, or experiment exports. Its perfect
case retains landmarks to isolate noise rather than reproduce the UI's
memory-free Perfect mode. Reported probe CTE is sampled at integration ticks.

Python is optional and used only for this independent check; if desired, install
NumPy and SciPy and run `python verification/independent_probe.py` from the project
folder. Probe results are labelled separately from MATLAB experiment outputs.

## Required MATLAB acceptance checks

MATLAB/Octave was unavailable on the authoring computer. The MATLAB application
has not been executed here. Run in MATLAB R2021a or newer:

```matlab
report = demoTest;
report = demoTest(true);
main
```

`demoTest` asks MATLAB to parse every source file using function-handle
introspection, then checks frame transforms, spatial projection, degenerate
triangulation, sensor bounds/reproducibility, map association, a straight
observed corridor, isolation from hidden reference geometry, braking, preset
track validity, and eight seconds of actual MATLAB simulation. The full option
asserts a completed default lap without cone collisions or boundary violations.
If any assertion fails, its message identifies the failed acceptance condition;
the simulator never changes to a hidden-reference controller to make a test pass.

Experiment graphs and CSV/MAT outputs are created from **actual MATLAB runs**
by `runExperiments`, `compareStrategies`, and `exportResults`. None are prefilled
with invented MATLAB measurements.
