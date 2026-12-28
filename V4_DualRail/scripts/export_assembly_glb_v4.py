"""Export V4 RM65-6FB MGN9 dual-mode gripper assemblies as 1:1 mm PBR GLB."""
import json
import struct
import sys
from pathlib import Path
import numpy as np

SCRATCH = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRATCH))
sys.dont_write_bytecode = True
import build_apple_gripper_v4 as bag




def write_pbr_glb(parts, path: Path):
    bin_chunks = bytearray()
    buffer_views, accessors, materials, meshes_json, nodes_json = [], [], [], [], []

    def pad4():
        rem = len(bin_chunks) % 4
        if rem:
            bin_chunks.extend(b"\x00" * (4 - rem))

    for name, mesh, rgb, metallic, roughness in parts:
        verts = np.asarray(mesh.vertices, dtype=np.float32)
        indices = np.asarray(mesh.triangles, dtype=np.uint32)
        if name.startswith(("apple_", "rm65_", "d435_")):
            mesh.compute_vertex_normals()
            norms = np.asarray(mesh.vertex_normals, dtype=np.float32)
            tris = indices.ravel()
        else:
            # Preserve sharp edges at deck, rail, tooth and counterbore boundaries.
            mesh.compute_triangle_normals()
            verts = verts[indices.ravel()]
            norms = np.repeat(np.asarray(mesh.triangle_normals, dtype=np.float32), 3, axis=0)
            tris = np.arange(len(verts), dtype=np.uint32)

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
        accessors.append({"bufferView": bv_idx, "componentType": 5125, "count": len(tris), "type": "SCALAR"})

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
        "asset": {"version": "2.0", "generator": "RM65-V4-DualRail-138.5"},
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
    with path.open("wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, total_len))
        f.write(struct.pack("<II", len(json_bytes), 0x4E4F534A))
        f.write(json_bytes)
        f.write(struct.pack("<II", len(bin_chunks), 0x004E4942))
        f.write(bin_chunks)
    print(f"Wrote {path} ({total_len/1024:.1f} KB, {len(nodes_json)} parts)")



if __name__ == "__main__":
    models = bag.prints()
    refs = bag.references()
    for mode in ("apple", "general"):
        parts = bag.assembly(models, general=mode=="general")
        for name, part, _ in parts:
            if name.startswith("4_"):
                vertices = np.asarray(part.vertices)
                post = vertices[vertices[:, 2] > 72.7 + 1e-5, 0]
                assert np.allclose([post.min(), post.max()], [-3.2, 3.2])
            elif name.startswith("MGN9_"):
                assert np.isclose(abs(part.get_axis_aligned_bounding_box().get_center()[0]), bag.RAIL_X)
        parts += refs if mode=="apple" else refs[:-1]
        path = bag.OUT_DIR / f"rm65_{mode}_gripper_v4_assembly.glb"
        write_pbr_glb([(n,m,c["rgb"],c["metallic"],c["roughness"]) for n,m,c in parts], path)
