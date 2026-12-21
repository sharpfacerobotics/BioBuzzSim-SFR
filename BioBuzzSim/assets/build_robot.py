"""Build the 30450 AdvantageScope robot from the team's December Onshape export.
Run with numpy and fast-simplification. All source dimensions are in metres.
"""
import json
import mmap
import struct
from collections import defaultdict
from functools import lru_cache
from pathlib import Path

import fast_simplification
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / "build" / "assets" / "Robot_SFRBioBuzzSim"
CAD = ROOT / "cad" / "SFRBIOBUZZmain_lazy.glb"
# Source transform is Z up, front toward -Y. Robot frame is X forward, Y left, Z up.
ORIGIN = np.array([-0.003607, 0.059300, -0.021855])
TURRET = np.array([-0.003607, 0.110180, 0])
# Order, pivots (mm in the robot frame) and body IDs are specific to this export.
# Keep the ordering in sync with MechanismPoses.java. Flywheel follows turret yaw.
PARTS = [
    ("Turret", (-50.880, 0, 0), set(range(977, 1046))),
    ("Ramp", (111.1, 0, 169.68), {94, 109, 261, 355, 1449, 1684, 1941}),
    ("Flywheel", (-102.546, -0.904, 298.903), {980,982,990,992,994,996,998,1006,1037,1045}),
    ("Intake", (193.8, 0, 91.55), {50,132,164,170,174,210,251,350,352}),
    ("Trigger A", (107.2, 0, 115.15), {58,103,105,113,199,347}),
    ("Trigger B", (61.9, 0, 138.65), {12,111,202,204,208,253}),
    ("Trigger C", (26.3, 0, 175.25), {98,124,126,259,269}),
    ("Trigger D", (-2.8, 0, 217.15), {34,72,134,231,233,249,379}),
    ("Squish", (-93.9, 0, 217.15), {166,239,321,323,325}),
]
# The working compression guide is 1004. The other two are detached design studies.
EXCLUDE = {60,82,107,263,978,984,1009,1011}
ROTATING = {node: i for i, (_, _, ids) in enumerate(PARTS) for node in ids}
BLUE = (0.032, 0.17, 0.61)
STEEL = (0.49, 0.53, 0.57)
RUBBER = (0.038, 0.046, 0.056)
MARK = (1.0, 0.55, 0.035)


def read_cad():
    with CAD.open("rb") as file:
        data = mmap.mmap(file.fileno(), 0, access=mmap.ACCESS_READ)
    magic, version, size, n, kind = struct.unpack_from("<4sIII4s", data)
    assert magic == b"glTF" and version == 2 and size == len(data) and kind == b"JSON"
    g = json.loads(data[20:20+n])
    if (len(g["nodes"]), len(g["meshes"])) != (2019, 315) or "Shooter" not in g["nodes"][976]["name"]:
        raise ValueError("New assembly revision. Check body IDs and pivots before rebuilding.")
    return g, data, n + 28


def compact(v, f, limit):
    # Weld the many individual Onshape faces before reducing triangle count.
    # Onshape exports modeled screw threads and finely treaded surfaces. Cluster
    # sub-mm detail before edge collapse to avoid carrying all of it into the viewer.
    pitch = .0009 if len(f) > 20000 else .00025 if len(f) > 1500 else .00002
    _, keep, inverse = np.unique(np.rint(v / pitch).astype('i4'), axis=0,
                                 return_index=True, return_inverse=True)
    v, f = v[keep], inverse.flatten()[f].astype('i4')
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]
    if len(f) > limit:
        # Work in mm so that the decimator's absolute error threshold is meaningful.
        v, f = fast_simplification.simplify(v * 1000., f, target_count=limit, agg=10)
        v /= 1000.
        assert np.isfinite(v).all()
    return v, f


def read_parts():
    g, binary, base = read_cad()
    parts = defaultdict(list)

    def array(i):
        item = g["accessors"][i]
        view = g["bufferViews"][item["bufferView"]]
        offset = base + view.get("byteOffset", 0) + item.get("byteOffset", 0)
        assert "byteStride" not in view
        if item["type"] == "VEC3":
            return np.ndarray((item["count"],3), "<f4", binary, offset)
        assert item["componentType"] == 5125
        return np.ndarray((item["count"] // 3,3), "<u4", binary, offset)

    @lru_cache(None)
    def mesh(k):
        grouped = defaultdict(list)
        for p in g["meshes"][k]["primitives"]:
            grouped[p["material"]].append((array(p["attributes"]["POSITION"]), array(p["indices"])))
        out = []
        for material, faces in grouped.items():
            color = g["materials"][material]["pbrMetallicRoughness"].get("baseColorFactor",[1,1,1])[:3]
            vertices, indices, total = [], [], 0
            for v, f in faces:
                vertices.append(v)
                indices.append(f + total)
                total += len(v)
            v = np.concatenate(vertices).astype('f8')
            f = np.concatenate(indices)
            # Retain hole patterns in large plates. Limit tiny repeated parts such as wheel rollers.
            longest = np.ptp(v, axis=0).max()
            if longest < 0.009:
                continue
            limit = 5200 if longest > .15 else 1600 if longest > .07 else 480 if longest > .03 else 120
            if k == 127:
                limit = 250
            v, f = compact(v, f, limit)
            if len(f):
                out.append((v, f, tuple(color)))
        return out

    def visit(i, parent):
        d = g["nodes"][i]
        matrix = parent @ np.array(d.get("matrix", np.eye(4))).reshape(4,4).T
        for child in d.get("children", []):
            visit(child, matrix)
        if "mesh" not in d or i in EXCLUDE:
            return
        part = ROTATING.get(i, -1)
        for v, f, color in mesh(d["mesh"]):
            xyz = np.einsum("ij,kj->ik", v, matrix[:3,:3]) + matrix[:3,3]
            if part in (0, 2):
                # The exported turret points to CAD +X. Rebase it at forward Hall zero.
                xyz -= TURRET
                xyz += np.array([-.050880, 0, -ORIGIN[2]])
            else:
                xyz -= ORIGIN
                xyz = xyz[:, [1,0,2]]
                xyz[:, 0] *= -1
            if part == 1 and i in (109, 261, 1941):
                color = BLUE
                if i == 109:
                    parts[part].append((xyz * [1,-1,1], f[:,::-1], color))
                else:
                    # Approximate the revised inverted lip around the bolt line.
                    xyz[:, 2] = 2 * .02415 - xyz[:, 2]
                    f = f[:,::-1]
            if part == 3 and i not in (132,350,352):
                continue  # Replace the old intake wheel pattern in details().
            if part in (4,5,6,7,8) and d["mesh"] in (5,29):
                color = RUBBER
            parts[part].append((xyz, f, color))
    visit(0, np.eye(4))
    return parts


def ring(center, inner, outer, width, arc=2*np.pi, start=0):
    """Annular solid on a robot Y axle, dimensions in mm."""
    steps = max(3, round(48 * arc / (2*np.pi)))
    v, f = [], []
    for j in range(steps+1):
        a = start + arc*j/steps
        for r, side in ((outer,-1),(outer,1),(inner,1),(inner,-1)):
            v.append([r*np.cos(a), side*width/2, r*np.sin(a)])
        for k in range(4):
            if j:
                a0, b0 = 4*(j-1)+k, 4*(j-1)+(k+1)%4
                f.extend([[a0,b0,b0+4],[a0,b0+4,a0+4]])
    if arc < 2*np.pi:
        z = steps*4
        f.extend([[0,2,1],[0,3,2],[z,z+1,z+2],[z,z+2,z+3]])
    return (np.array(v)+center)/1000., np.array(f)


def details(parts):
    # Six 60 mm inertia discs. Width is estimated from remaining space between the plates.
    axle = np.array(PARTS[2][1])
    for sign in (-1,1):
        for y in (21.5,32.5,43.5):
            parts[2].append((*ring(axle+[0,sign*y,0], 5, 30, 10.7), STEEL))
    # Index marks make the spin of otherwise symmetric rollers visible in slow replay.
    for i, r, width in [(2,36,20),(4,24,28),(5,24,24),(6,24,24),(7,16,34),(8,16,24)]:
        parts[i].append((*ring(PARTS[i][1], r-.5, r+.35, width, .18), MARK))
    for y in (-89.5, -52.5, -13.5, 29.5, 79.5, 115.5):
        axle = np.array(PARTS[3][1])+[0,y,0]
        # Flexible wheel proxy with a hub and swept spokes, using the CAD diameter.
        parts[3].append((*ring(axle, 4, 11, 13), RUBBER))
        parts[3].append((*ring(axle, 26, 31.75, 13), RUBBER))
        for j in range(8):
            v, f = ring([0,0,0], 10, 27, 12, .25, np.pi*j/4)
            a = (np.linalg.norm(v[:,[0,2]],axis=1)-.01)*22
            x,z = v[:,0].copy(),v[:,2].copy()
            v[:,0], v[:,2] = x*np.cos(a)-z*np.sin(a), z*np.cos(a)+x*np.sin(a)
            parts[3].append((v+axle/1000., f, RUBBER))
        parts[3].append((*ring(axle, 29, 32, 13.2, .22), MARK))
    parts[3].append((*ring(np.array(PARTS[3][1])+[0,7,0], 4, 52, 8, .15), MARK))
    parts[3].append((*ring(np.array(PARTS[3][1])+[0,7,0], 4, 52, 8, .15, np.pi), MARK))


def write_glb(path, pieces):
    # Flat shading preserves sheet-metal edges. Batch geometry by material.
    groups = defaultdict(list)
    for v, f, color in pieces:
        groups[color].append(v[f])
    raw = bytearray()
    primitives, materials, accessors, views = [], [], [], []

    def add(v):
        v = np.ascontiguousarray(v, dtype='<f4')
        i = len(views)
        views.append(dict(buffer=0, byteOffset=len(raw), byteLength=v.nbytes, target=34962))
        accessors.append(dict(bufferView=i, componentType=5126, count=len(v), type="VEC3",
                              min=v.min(axis=0).tolist(), max=v.max(axis=0).tolist()))
        raw.extend(v.tobytes())
        return i

    for color, pieces in groups.items():
        t = np.concatenate(pieces)
        n = np.cross(t[:,1]-t[:,0], t[:,2]-t[:,0])
        length = np.linalg.norm(n,axis=1)
        good = length > 1e-12
        if not good.any():
            continue
        normals = (n[good]/length[good,None]).repeat(3,axis=0)
        points = t[good].reshape(-1,3)
        assert np.isfinite(points).all() and np.abs(points).max() < .46
        primitives.append(dict(attributes=dict(POSITION=add(points), NORMAL=add(normals)),
                               material=len(materials)))
        materials.append(dict(doubleSided=True,pbrMetallicRoughness=dict(
            baseColorFactor=list(color)+[1],metallicFactor=.18,roughnessFactor=.52)))
    assert primitives
    g = dict(asset=dict(version="2.0", generator="SFR BioBuzzSim"),scene=0,scenes=[dict(nodes=[0])],
             nodes=[dict(mesh=0)],meshes=[dict(primitives=primitives)], materials=materials,
             accessors=accessors,bufferViews=views,buffers=[dict(byteLength=len(raw))])
    desc = json.dumps(g,separators=(',',':')).encode()
    desc += b' '*(-len(desc)%4)
    path.write_bytes(struct.pack("<4sIII4s",b"glTF",2,28+len(desc)+len(raw),len(desc),b"JSON") +
                     desc + struct.pack("<I4s",len(raw),b"BIN\0") + raw)
    print(path.name, len(raw)//72, "triangles")


def main():
    DEST.mkdir(parents=True, exist_ok=True)
    parts = read_parts()
    details(parts)
    config = dict(name="SFR BioBuzz Sim", isFTC=True, rotations=[], position=[0,0,0],
                  cameras=[], disableSimplification=True, components=[])
    write_glb(DEST / "model.glb",parts[-1])
    for i,(name,pivot,_) in enumerate(PARTS):
        print(name, end=' ')
        write_glb(DEST / f"model_{i}.glb",parts[i])
        config["components"].append(dict(zeroedRotations=[],zeroedPosition=[-x/1000 for x in pivot]))
    (DEST / "config.json").write_text(json.dumps(config,indent=2)+"\n")


if __name__ == "__main__":
    main()
