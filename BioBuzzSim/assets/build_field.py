"""Build a local AdvantageScope field override and articulated robot from installed FTC assets."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import shutil
import struct
import zipfile

ROOT = Path(__file__).resolve().parents[1]
ASCOPE = Path.home() / 'Library/Application Support/AdvantageScope'
FIELD = 'Field3d_SFRBioBuzzSim'
ROBOT = 'Robot_SFRBioBuzzSim'
PARK = 4  # Hide unposed components below the floor on pre-animation logs.


def read_glb(path):
    raw = path.read_bytes()
    magic, version, size, n, kind = struct.unpack_from('<4sIII4s', raw)
    nbytes, chunk = struct.unpack_from('<I4s', raw, 20+n)
    if (magic, version, size, kind, chunk, nbytes) != (b'glTF', 2, len(raw), b'JSON', b'BIN\0', len(raw)-28-n):
        raise ValueError('Expected a GLB with one embedded buffer')
    return json.loads(raw[20:20+n]), raw[28+n:]


def write_glb(path, model, binary):
    desc = json.dumps(model, separators=(',', ':')).encode()
    desc += b' ' * (-len(desc) % 4)
    binary += b'\0' * (-len(binary) % 4)
    path.write_bytes(struct.pack('<4sIII4s', b'glTF', 2, 28+len(desc)+len(binary), len(desc), b'JSON')
                     + desc + struct.pack('<I4s', len(binary), b'BIN\0') + binary)


def component(model, binary, index, pivot):
    """Copy only the moving assembly, including shared meshes and their indexed geometry."""
    compact = dict(asset=model['asset'], scene=0, scenes=[dict(nodes=[0])], nodes=[], meshes=[],
                   materials=[], accessors=[], bufferViews=[])
    data = bytearray()
    remap = {}

    def copy(kind, old):
        if (kind, old) in remap:
            return remap[kind, old]
        entry = deepcopy(model[kind][old])
        new = remap[kind, old] = len(compact[kind])
        compact[kind].append(entry)
        if kind == 'nodes':
            if 'children' in entry:
                entry['children'] = [copy(kind, child) for child in entry['children']]
            if 'mesh' in entry:
                entry['mesh'] = copy('meshes', entry['mesh'])
        elif kind == 'meshes':
            for part in entry['primitives']:
                part['attributes'] = {k: copy('accessors', a) for k,a in part['attributes'].items()}
                if 'indices' in part:
                    part['indices'] = copy('accessors', part['indices'])
                part['material'] = copy('materials', part['material'])
        elif kind == 'accessors':
            # The original field packs many unrelated meshes into the same bufferView.
            view = deepcopy(model['bufferViews'][entry['bufferView']])
            stride = {(5126,'VEC3'):12, (5123,'SCALAR'):2, (5125,'SCALAR'):4}[entry['componentType'],entry['type']]
            if view.get('byteStride',stride) != stride:
                raise ValueError('Unexpected interleaved field mesh')
            start = view.get('byteOffset',0) + entry.pop('byteOffset',0)
            data.extend(b'\0' * (-len(data) % 4))
            view.update(byteOffset=len(data), byteLength=stride*entry['count'])
            data.extend(binary[start:start + view['byteLength']])
            entry['bufferView'] = len(compact['bufferViews'])
            compact['bufferViews'].append(view)
        return new

    copy('nodes', index)
    # Field Rx(90) then inverse center-rotated Rz(90) maps glTF xyz to FTC zxy.
    # Remove the pivot in the resting pose before applying the helper's joint angle.
    compact['nodes'][0].update(rotation=[.5,.5,.5,.5], translation=[-pivot[0],-pivot[1],-pivot[2]-PARK])
    compact['buffers'] = [dict(byteLength=len(data))]
    return compact, bytes(data)


def enable_component_shadows(path):
    """The desktop RobotManager excludes each component's last mesh from
    shadow casting (the base robot ends in its swerve overlay). The worker
    groups opaque primitives first, then transparent ones. Reserve its last
    slot with a zero-area transparent triangle on opaque-only components.
    No pixels, extents, component IDs or collision surfaces are added.
    """
    model, binary = read_glb(path)
    if any(m.get('alphaMode') == 'BLEND' and
           m['pbrMetallicRoughness'].get('baseColorFactor', [1]*4)[3] < .75
           for m in model['materials']):
        return
    # Reuse one vertex on the component. Repeating its index is intentional.
    mesh = model['meshes'][0]
    attributes = mesh['primitives'][0]['attributes']
    if 'POSITION' not in attributes or 'NORMAL' not in attributes:
        raise ValueError(f'Missing surface data in {path}')
    model['bufferViews'].append(dict(buffer=0, byteOffset=len(binary), byteLength=6, target=34963))
    binary += bytes(8)
    model['buffers'][0]['byteLength'] = len(binary)
    model['accessors'].append(dict(bufferView=len(model['bufferViews'])-1,
                                   componentType=5123, count=3, type='SCALAR'))
    model['materials'].append(dict(name='Shadow slot', alphaMode='BLEND',
                                  pbrMetallicRoughness=dict(baseColorFactor=[0,0,0,0])))
    mesh['primitives'].append(dict(attributes=attributes, indices=len(model['accessors'])-1,
                                   material=len(model['materials'])-1))
    write_glb(path, model, binary)


def build(stock, output):
    config = json.loads((stock/'config.json').read_text())
    model, binary = read_glb(stock/'model.glb')
    nodes = model['nodes']
    root = nodes[model['scenes'][model['scene']]['nodes'][0]]
    if not (config['isFTC'] and config['name'] == '2026-2027 Field'
            and config['coordinateSystem'] == 'center-rotated' and config['position'] == [0,0,0]
            and config['rotations'] == [dict(axis='x', degrees=90)]
            and config['gamePieces'][0]['name'] == 'Pollen' and len(config['gamePieces']) == 3
            and set(root) == {'name','children'} and 'textures' not in model):
        raise ValueError('Expected the unmodified 2026-2027 FTC V1 field')
    field, robot = output/FIELD, output/ROBOT
    field.mkdir(parents=True, exist_ok=True)
    robot.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(ROOT/'assets'/(ROBOT+'.zip')) as z:
        for name in ['config.json','model.glb'] + [f'model_{i}.glb' for i in range(23)]:
            (robot/name).write_bytes(z.read(f'{ROBOT}/{name}'))
    rig = json.loads((robot/'config.json').read_text())
    if len(rig['components']) != 23:
        raise ValueError('Expected the 23-part BioBuzzSim base robot')
    for color, sign in [('Blue', 1), ('Red', -1)]:
        label = f'am-5853-{color} Hive <1>'
        index, = [i for i in root['children'] if nodes[i].get('name') == label]
        if set(nodes[index]) != {'name','children'}:
            raise ValueError(f'Unexpected assembly transform on {label}')
        # Staged geometry is automatically hidden by the saved Game Piece sources.
        name = nodes[index]['name'] = 'SFR'+color+'Hive'
        config['gamePieces'][0]['stagedObjects'].append(name)
        write_glb(robot/f"model_{len(rig['components'])}.glb", *component(model, binary, index, (0,sign*.32375,1.1165)))
        rig['components'].append(dict(zeroedPosition=[0,0,PARK], zeroedRotations=[]))
    # The four corners each contain two distinct riveted panels. Keep the
    # corner hinges and straps stationary. Include seam fasteners with the
    # four center assemblies. V1 node order is verified before repackaging.
    perimeter, = [i for i in root['children'] if 'FTC Perimeter RevB' in nodes[i]['name']]
    descendants = set(nodes[perimeter]['children'])
    for child in list(descendants):
        descendants.update(nodes[child].get('children', []))
    for side, indexes in enumerate([(697,715,841), (679,607,769), (751,643,814), (851,572,804)]):
        for slot, index in enumerate(indexes):
            label = 'Center FTC Perimeter Assembly' if slot == 1 else 'Riveted FTC Panel'
            if index not in descendants or not nodes[index]['name'].startswith(label) or set(nodes[index]) != {'name','children'}:
                raise ValueError('Unexpected FTC V1 perimeter assembly')
            name = nodes[index]['name'] = f'SFRWall{side}Panel{slot}'
            config['gamePieces'][0]['stagedObjects'].append(name)
            # FTC center-rotated field axes. The two free wings pivot about
            # their centers by the angle calculated in physics/walls.mjs.
            normal = (-1 if side < 2 else 1)*1.803
            parallel = (slot-1)*1.189
            x,y = (normal,parallel) if side % 2 == 0 else (parallel,normal)
            part = component(model, binary, index, (x,y,0))
            write_glb(robot/f"model_{len(rig['components'])}.glb", *part)
            rig['components'].append(dict(zeroedPosition=[0,0,PARK], zeroedRotations=[]))
    # Retain the original component order. Append the frame and the four
    # flower mounts in physics/constants.mjs order. Each base is a joint.
    mounts = [
        ('am-5854: Frame <1>', 'SFRHiveFrame', (0,0,0)),
        ('am-5855: Flower Assembly <1>', 'SFRFlower1', (-1.7282,-.5942,0)),
        ('am-5855: Flower Assembly <4>', 'SFRFlower4', (-.5942,1.7282,0)),
        ('am-5855: Flower Assembly <2>', 'SFRFlower2', (1.7282,.5942,0)),
        ('am-5855: Flower Assembly <3>', 'SFRFlower3', (.5942,-1.7282,0)),
    ]
    for label, name, base in mounts:
        index, = [i for i in root['children'] if nodes[i].get('name') == label]
        if set(nodes[index]) != {'name','children'}:
            raise ValueError(f'Unexpected assembly transform on {label}')
        nodes[index]['name'] = name
        config['gamePieces'][0]['stagedObjects'].append(name)
        write_glb(robot/f"model_{len(rig['components'])}.glb", *component(model,binary,index,base))
        rig['components'].append(dict(zeroedPosition=[0,0,PARK], zeroedRotations=[]))
    # Opaque mechanisms, frame and flowers need the reserved shadow slot.
    # Leave light spill and translucent walls and hives as supplied.
    for i in [*range(13), *range(37,42)]:
        enable_component_shadows(robot/f'model_{i}.glb')
    write_glb(field/'model.glb', model, binary)
    for i in range(3):
        shutil.copyfile(stock/f'model_{i}.glb', field/f'model_{i}.glb')
    for directory, settings in [(field,config), (robot,rig)]:
        (directory/'config.json').write_text(json.dumps(settings, indent=2)+'\n')
        print('Built', directory)


def install(output, target):
    # Only update our two named folders. Never replace the stock field, settings or layout.
    files = []
    for name, count in [(ROBOT,42),(FIELD,3)]:
        folder = target/name
        config = folder/'config.json'
        if folder.is_symlink() or (config.exists() and json.loads(config.read_text())['name'] !=
                                  json.loads((output/name/'config.json').read_text())['name']):
            raise ValueError(f'Unexpected destination {folder}')
        for filename in ['model.glb'] + [f'model_{i}.glb' for i in range(count)] + ['config.json']:
            if (folder/filename).is_symlink():
                raise ValueError(f'Unexpected link in {folder}')
            files.append((output/name/filename, folder/filename))
    for src, dst in files:
        dst.parent.mkdir(parents=True, exist_ok=True)
        if not dst.exists() or src.read_bytes() != dst.read_bytes():
            shutil.copyfile(src, dst)
    print('Installed in',target)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stock', type=Path, default=ASCOPE/'autoAssets/Field3d_20262027FTCFieldV1')
    parser.add_argument('--user-assets', type=Path, default=ASCOPE/'userAssets')
    parser.add_argument('--install', action='store_true')
    args = parser.parse_args()
    output = ROOT/'build'/'animated'
    build(args.stock, output)
    if args.install:
        install(output, args.user_assets)
