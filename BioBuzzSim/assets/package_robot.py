"""Validate and bundle the simulator asset for a teammate without the original CAD."""
import json
from pathlib import Path
import struct
import zipfile

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / 'build/assets/Robot_SFRBioBuzzSim'


def package():
    config = MODEL / 'config.json'
    data = json.loads(config.read_text())
    assert data['name'] == 'SFR BioBuzz Sim' and len(data['components']) == 23
    files = [config, MODEL / 'model.glb'] + [MODEL / f'model_{i}.glb' for i in range(23)]
    for i, path in enumerate(files[1:], -1):
        with path.open('rb') as f:
            header, version, size, n, kind = struct.unpack('<4sIII4s', f.read(20))
            assert (header, version, kind, size) == (b'glTF', 2, b'JSON', path.stat().st_size)
            model = json.loads(f.read(n))
        assert model['meshes'][0]['primitives']
        if i < 9:
            continue
        pivot = [-v for v in data['components'][i]['zeroedPosition']]
        positions = [model['accessors'][p['attributes']['POSITION']] for p in model['meshes'][0]['primitives']]
        if i < 13:
            for axis in range(3):
                lo = min(a['min'][axis] for a in positions)
                hi = max(a['max'][axis] for a in positions)
                assert abs((lo + hi) / 2 - pivot[axis]) < .002
                assert .035 < hi - lo < .107
        else:
            assert model['nodes'][0]['translation'] == [0,0,-4]
            assert abs(pivot[2] + 4 - .227775) < 1e-6
            assert any(m.get('alphaMode')=='BLEND' for m in model['materials'])
            assert all(m['emissiveFactor'] for m in model['materials'])
            assert any(min(m['emissiveFactor']) > .95 for m in model['materials'])
            assert any(a['min'][1] < -.115 and a['max'][1] > .115 for a in positions)
    target = ROOT / 'assets' / (MODEL.name + '.zip')
    with zipfile.ZipFile(target, 'w', zipfile.ZIP_DEFLATED, compresslevel=7) as output:
        for path in files:
            output.write(path, f'{MODEL.name}/{path.name}')
    with zipfile.ZipFile(target) as check:
        assert check.testzip() is None
    print(target, target.stat().st_size, 'bytes')


if __name__ == '__main__':
    package()
