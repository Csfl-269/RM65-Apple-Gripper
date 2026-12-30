"""Export V4 RM65-6FB MGN9 dual-mode gripper assemblies as 1:1 mm PBR GLB."""
import json
import struct
import sys
from pathlib import Path
import numpy as np

SCRATCH = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRATCH))
sys.dont_write_bytecode = True
import build_apple_gripper_v4_single as bag


def preview_geometry(name, mesh):
    # Decimation returns a new mesh. Leave the printable parts and hardware intact.
    # Preserve the straight jaw's full contact rectangle and sharp edges.
    if name.startswith("7_apple_finger"):
        mesh = mesh.simplify_quadric_decimation(40_000)

    # Test area at the precision actually written to the GLB.
    verts = np.asarray(mesh.vertices, dtype="<f4")
    faces = np.asarray(mesh.triangles)
    points = verts[faces].astype(np.float64)
    cross = np.cross(points[:, 1] - points[:, 0], points[:, 2] - points[:, 0])
    area = np.linalg.norm(cross, axis=1)
    keep = area > 0
    if not keep.any() or not np.isfinite(area).all():
        raise ValueError(f"{name}: invalid preview geometry")
    faces, points = faces[keep], points[keep]
    normals = cross[keep] / area[keep, None]

    # Pair the two directed uses of each manifold edge by sorted endpoint IDs.
    # Each corner starts in its own smoothing group. Join matching endpoints
    # only across smooth edges, so separate fans at a vertex stay separate.
    corners = np.arange(faces.size).reshape(-1, 3)
    edges = np.stack((corners, np.roll(corners, -1, axis=1)), axis=-1).reshape(-1, 2)
    ids = faces.ravel()[edges]
    keys = ids.min(axis=1).astype(np.int64) * len(verts) + ids.max(axis=1)
    order = keys.argsort()
    starts = np.flatnonzero(np.r_[True, np.diff(keys[order]) != 0, True])
    first = starts[:-1][np.diff(starts) == 2]
    a, b = order[first], order[first + 1]
    smooth = (ids[a, 0] == ids[b, 1]) & (
        np.sum(normals[a // 3] * normals[b // 3], axis=1) >= np.cos(np.radians(30))
    )
    left, right = edges[a[smooth]].ravel(), edges[b[smooth], ::-1].ravel()
    group = corners.ravel().copy()
    while True:
        x, y = group[left], group[right]
        if np.array_equal(x, y):
            break
        np.minimum.at(group, np.maximum(x, y), np.minimum(x, y))
        group = group[group]

    # Weight by corner angle to avoid bias from long, thin CAD triangles.
    roots, indices = np.unique(group, return_inverse=True)
    verts = verts[faces.ravel()[roots]]
    u = np.roll(points, 1, axis=1) - points
    v = np.roll(points, -1, axis=1) - points
    angles = np.arctan2(area[keep, None], np.sum(u * v, axis=2))
    norms = np.zeros((len(verts), 3))
    np.add.at(norms, indices, (normals[:, None] * angles[:, :, None]).reshape(-1, 3))
    lengths = np.linalg.norm(norms, axis=1)
    if not np.all(lengths > 0):
        raise ValueError(f"{name}: invalid preview normals")
    if len(verts) > 65535:
        raise ValueError(f"{name}: too many vertices for uint16 indices")
    tris = indices.astype("<u2")
    unit = (norms / lengths[:, None]).astype("<f4")
    assert np.allclose(np.linalg.norm(unit, axis=1), 1, atol=1e-6)
    assert tris.size % 3 == 0 and tris.max() < len(verts)
    return verts, unit, tris


def write_pbr_glb(parts, path: Path):
    bin_chunks = bytearray()
    buffer_views, accessors, materials, meshes_json, nodes_json = [], [], [], [], []

    def pad4():
        rem = len(bin_chunks) % 4
        if rem:
            bin_chunks.extend(b"\x00" * (4 - rem))

    print(f"{path.name}\n{'part':34} {'triangles in -> out':>19}  {'vertices':>9}  {'bytes':>10}")
    for name, mesh, rgb, metallic, roughness in parts:
        verts, norms, tris = preview_geometry(name, mesh)
        size = verts.nbytes + norms.nbytes + tris.nbytes
        print(f"{name:34} {len(mesh.triangles):8} -> {len(tris)//3:7}  {len(verts):9}  {size:10}")

        pad4()
        pos_off = len(bin_chunks)
        bin_chunks.extend(verts.tobytes())
        bv_pos = len(buffer_views)
        buffer_views.append({"buffer": 0, "byteOffset": pos_off, "byteLength": verts.nbytes, "target": 34962})
        acc_pos = len(accessors)
        accessors.append({
            "bufferView": bv_pos, "componentType": 5126, "count": len(verts), "type": "VEC3",
            "min": verts.min(axis=0).tolist(), "max": verts.max(axis=0).tolist(),
        })

        pad4()
        nrm_off = len(bin_chunks)
        bin_chunks.extend(norms.tobytes())
        bv_nrm = len(buffer_views)
        buffer_views.append({"buffer": 0, "byteOffset": nrm_off, "byteLength": norms.nbytes, "target": 34962})
        acc_nrm = len(accessors)
        accessors.append({"bufferView": bv_nrm, "componentType": 5126, "count": len(norms), "type": "VEC3"})

        pad4()
        idx_off = len(bin_chunks)
        bin_chunks.extend(tris.tobytes())
        bv_idx = len(buffer_views)
        buffer_views.append({"buffer": 0, "byteOffset": idx_off, "byteLength": tris.nbytes, "target": 34963})
        acc_idx = len(accessors)
        accessors.append({"bufferView": bv_idx, "componentType": 5123, "count": len(tris), "type": "SCALAR"})

        mat_id = len(materials)
        materials.append({
            "name": f"mat_{name}",
            "pbrMetallicRoughness": {
                "baseColorFactor": [float(rgb[0]), float(rgb[1]), float(rgb[2]), 1.0],
                "metallicFactor": float(metallic),
                "roughnessFactor": float(roughness),
            },
            "doubleSided": True,
        })

        mesh_id = len(meshes_json)
        meshes_json.append({
            "name": name,
            "primitives": [{"attributes": {"POSITION": acc_pos, "NORMAL": acc_nrm},
                            "indices": acc_idx, "material": mat_id}],
        })
        nodes_json.append({"name": name, "mesh": mesh_id})

    pad4()
    gltf = {
        "asset": {"version": "2.0", "generator": "RM65-V4-SingleRail-134"},
        "scene": 0,
        "scenes": [{"name": path.stem, "nodes": list(range(len(nodes_json)))}],
        "nodes": nodes_json,
        "meshes": meshes_json,
        "materials": materials,
        "accessors": accessors,
        "bufferViews": buffer_views,
        "buffers": [{"byteLength": len(bin_chunks)}],
    }

    json_bytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    while len(json_bytes) % 4:
        json_bytes += b" "

    total_len = 12 + 8 + len(json_bytes) + 8 + len(bin_chunks)
    if total_len >= 5 * 1024**2:
        raise ValueError(f"{path.name} exceeds preview budget ({total_len} bytes)")
    assert total_len < 5 * 1024**2, total_len
    with path.open("wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, total_len))
        f.write(struct.pack("<II", len(json_bytes), 0x4E4F534A))
        f.write(json_bytes)
        f.write(struct.pack("<II", len(bin_chunks), 0x004E4942))
        f.write(bin_chunks)
    print(f"Wrote {path} ({total_len:,} bytes, {total_len/1024**2:.2f} MiB, {len(nodes_json)} parts)")



if __name__ == "__main__":
    models = bag.prints()
    assert bag.RAIL_X == 0.0
    for mode in ("apple", "general"):
        parts = bag.assembly(models, general=mode=="general")
        for name, part, _ in parts:
            if name.startswith("4_"):
                assert np.allclose([part.get_min_bound()[2],part.get_max_bound()[2]], [64.8,89.5])
            elif name.startswith("6_"):
                assert np.allclose([part.get_min_bound()[2],part.get_max_bound()[2]], [84.5,100.7])
            elif name.startswith(("7_", "8_")):
                assert np.isclose(part.get_axis_aligned_bounding_box().get_extent()[0], 21)
            elif name.startswith("MGN9_"):
                assert np.allclose([part.get_min_bound()[1],part.get_max_bound()[1]],[-60,60])
                assert np.isclose(abs(part.get_axis_aligned_bounding_box().get_center()[0]), bag.RAIL_X)
        assert sum("_bolt_" in n for n,_,_ in parts)==30
        assert sum("_insert_" in n and np.allclose(c["rgb"],bag.BRASS) for n,_,c in parts)==12
        assert not any(n.startswith(("rm65_", "d435_")) for n,_,_ in parts)
        path = bag.OUT_DIR / f"rm65_{mode}_gripper_v4_single_assembly.glb"
        write_pbr_glb([(n,m,c["rgb"],c["metallic"],c["roughness"]) for n,m,c in parts], path)
