"""Structural source audit only. This is not a MATLAB parser or runtime test."""
import json
import re
from pathlib import Path

root = Path(__file__).resolve().parents[1]
required = '''main defaultConfig generateTrack trackEditor generateCones
simulateSensor updateConeMap computeDelaunay filterDelaunayEdges generateMidpoints
reconstructCentreline smoothPath purePursuitController updateVehicle
visualizeSimulation evaluatePerformance runExperiments planPath
initializeSimulation stepSimulation runHeadless summarizeRun exportResults
compareStrategies plotExperimentResults environmentElevation simulationSettings
projectPolyline segmentsCross toLocal toWorld wrapAngle validateTrack demoTest'''.split()
files = sorted(root.glob('*.m'))
for name in required:
    assert (root / (name + '.m')).is_file(), f'Missing module: {name}'
for file in files:
    first = file.read_text().splitlines()[0]
    match = re.search(r'function\s+(?:(?:\[[^]]*\]|\w+)\s*=\s*)?(\w+)\s*\(', first)
    assert match and match[1] == file.stem, f'Entry-point mismatch: {file.name}'
    assert not re.search(r'\b(?:TODO|FIXME|NotImplemented)\b', file.read_text()), file.name
autonomy = ['planPath', 'computeDelaunay', 'filterDelaunayEdges', 'generateMidpoints',
            'reconstructCentreline', 'smoothPath', 'purePursuitController']
for name in autonomy:
    lines = [line for line in (root / (name + '.m')).read_text().splitlines()
             if not line.lstrip().startswith('%')]
    text = '\n'.join(lines)
    assert not re.search(r'\b(?:env|environment)\s*\.|\.reference\b|\.cones\b', text), name
assert 'delaunayTriangulation(' in (root / 'computeDelaunay.m').read_text()
assert 'purePursuitController(' in (root / 'stepSimulation.m').read_text()
surface = (root / 'environmentElevation.m').read_text()
assert 'evaluation' not in '\n'.join(line for line in surface.splitlines() if not line.lstrip().startswith('%'))
assert 's.evaluation' not in re.search(r'environmentElevation\([^;]+', (root / 'stepSimulation.m').read_text())[0]
result = dict(source_files=len(files), source_lines=sum(len(f.read_text().splitlines()) for f in files),
              entrypoints='pass', required_modules='pass', no_placeholders='pass',
              autonomy_reference_isolation='pass', matlab_executed=False,
              limitation='Text-level checks cannot establish MATLAB syntax or runtime correctness.')
(root / 'verification' / 'source_audit_results.json').write_text(json.dumps(result, indent=2))
print(json.dumps(result, indent=2))
