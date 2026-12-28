"""Export V2 RM65-6FB Dual-Rod Stepper Apple Gripper assembly as 1:1 mm PBR GLB."""
import json
import math
import struct
import sys
from pathlib import Path
import numpy as np
import open3d as o3d

SCRATCH = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRATCH))
import build_apple_gripper as bag

OUT_GLB = bag.OUT_DIR / "rm65_apple_gripper_assembly.glb"


def write_pbr_glb(parts, path: Path):
    bin_chunks = bytearray()
    buffer_views, accessors, materials, meshes_json, nodes_json = [], [], [], [], []

    def pad4():
        rem = len(bin_chunks) % 4
        if rem:
            bin_chunks.extend(b"\x00" * (4 - rem))

    for name, mesh, rgb, metallic, roughness in parts:
        m = o3d.geometry.TriangleMesh(mesh)
        m.compute_vertex_normals()
        verts = np.asarray(m.vertices, dtype=np.float32).copy()
        verts[:, 2] -= 52.0  # center vertically in CAD Viewport
        norms = np.asarray(m.vertex_normals, dtype=np.float32).copy()
        tris = np.asarray(m.triangles, dtype=np.uint32).reshape(-1).copy()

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
        "asset": {"version": "2.0", "generator": "RM65-AppleGripper-V2"},
        "scene": 0,
        "scenes": [{"name": "RM65_Apple_Gripper_V2", "nodes": list(range(len(nodes_json)))}],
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


def main():
    p01, _ = bag.build_part_01_flange_base()
    p02, _ = bag.build_part_02_motor_gearbox_body()
    p03, _ = bag.build_part_03_gearbox_rail_cover()
    p04, _ = bag.build_part_04_pinion_gear()
    ht = math.pi / bag.Z_TEETH
    p04.rotate(np.array([[math.cos(ht), -math.sin(ht), 0], [math.sin(ht), math.cos(ht), 0], [0, 0, 1]]), center=(0, 0, 0))
    p05_l, _ = bag.build_part_05_rack_saddle(side=+1)
    p05_r, _ = bag.build_part_05_rack_saddle(side=-1)
    p06_l, _ = bag.build_part_06_apple_finger(side=+1)
    p06_r, _ = bag.build_part_06_apple_finger(side=-1)
    m_body, m_drv, m_shaft, rods, bearings = bag.build_hardware_visuals()
    apple = bag.make_apple_mesh(40.0, (0.0, 0.0, bag.TCP_Z))
    wrist = bag.load_rm65_wrist_and_d435_mm()

    parts = []
    for name, mesh, mat in wrist:
        parts.append((name, mesh, tuple(mat["rgb"]), mat["metallic"], mat["roughness"]))
    parts.extend([
        ("01_rm65_flange_base",      p01,      (0.20, 0.25, 0.32), 0.15, 0.45),
        ("02_motor_gearbox_body",    p02,      (0.92, 0.94, 0.96), 0.05, 0.42),
        ("03_gearbox_rail_cover",    p03,      (0.80, 0.85, 0.90), 0.08, 0.45),
        ("04_pinion_gear_m15_z16",   p04,      (0.06, 0.56, 0.55), 0.10, 0.38),
        ("05_rack_saddle_left",      p05_l,    (0.14, 0.44, 0.72), 0.08, 0.42),
        ("05_rack_saddle_right",     p05_r,    (0.14, 0.44, 0.72), 0.08, 0.42),
        ("06_apple_finger_left",     p06_l,    (0.92, 0.45, 0.14), 0.05, 0.48),
        ("06_apple_finger_right",    p06_r,    (0.92, 0.45, 0.14), 0.05, 0.48),
        ("guide_rods_6mm_steel",     rods,     (0.82, 0.85, 0.88), 0.90, 0.18),
        ("lm6uu_linear_bearings_x4", bearings, (0.55, 0.58, 0.63), 0.80, 0.28),
        ("nema17_motor_42_28",       m_body,   (0.15, 0.16, 0.18), 0.45, 0.35),
        ("emm42_v5_driver_pcb",      m_drv,    (0.12, 0.42, 0.26), 0.20, 0.40),
        ("motor_shaft_5mm",          m_shaft,  (0.78, 0.80, 0.83), 0.85, 0.22),
        ("apple_80mm_reference",     apple,    (0.82, 0.14, 0.12), 0.02, 0.35),
    ])
    write_pbr_glb(parts, OUT_GLB)


if __name__ == "__main__":
    main()

