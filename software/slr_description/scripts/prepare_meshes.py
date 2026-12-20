import json
import os
import shutil
import struct
import numpy as np

DESC_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MESH_DIR = os.path.join(DESC_DIR, "meshes")
RAW_DIR = os.path.join(DESC_DIR, "meshes_raw")
DATA_JSON = os.path.join(DESC_DIR, "config", "export_data.json")
PARSED_JSON = os.path.normpath(os.path.join(DESC_DIR, "..", "..", "cad", "ModelPreURDF", "parsed_links.json"))

STL_DTYPE = np.dtype([
    ("normal", "<3f4"),
    ("v1", "<3f4"),
    ("v2", "<3f4"),
    ("v3", "<3f4"),
    ("attr", "<u2"),
])


def load_binary_stl(path: str) -> np.ndarray:
    with open(path, "rb") as f:
        data = f.read()
    n = struct.unpack_from("<I", data, 80)[0]
    return np.frombuffer(data, dtype=STL_DTYPE, offset=84, count=n).copy()


def write_binary_stl(path: str, tris: np.ndarray, header_text: str = "SLR lossless STL"):
    header = header_text.encode("ascii", errors="ignore")[:80].ljust(80, b"\x00")
    with open(path, "wb") as f:
        f.write(header)
        f.write(struct.pack("<I", len(tris)))
        f.write(tris.tobytes())


def write_lossless_obj(stl_path: str, obj_path: str):
    tris = load_binary_stl(stl_path)
    verts = np.stack([tris["v1"], tris["v2"], tris["v3"]], axis=1).reshape(-1, 3)
    uverts, inv = np.unique(verts, axis=0, return_inverse=True)
    faces = inv.reshape(-1, 3) + 1
    with open(obj_path, "w", encoding="utf-8") as f:
        f.write(f"# Lossless OBJ converted from {os.path.basename(stl_path)}\n")
        for v in uverts:
            f.write(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")
        for fa in faces:
            f.write(f"f {fa[0]} {fa[1]} {fa[2]}\n")
    return len(tris), len(uverts)


def tri_keys(tris: np.ndarray, shift=None):
    v = np.stack([tris["v1"], tris["v2"], tris["v3"]], axis=1)
    if shift is not None:
        v = v + shift[None, None, :]
    q = np.round(v * 1e5).astype(np.int64)
    return [tuple(sorted(map(tuple, tri))) for tri in q]


def to_mat(I):
    return np.array([
        [I["ixx"], I["ixy"], I["ixz"]],
        [I["ixy"], I["iyy"], I["iyz"]],
        [I["ixz"], I["iyz"], I["izz"]],
    ], dtype=float)


def main():
    with open(DATA_JSON, "r", encoding="utf-8") as f:
        data = json.load(f)

    # 1. Restore lossless left_shank.STL & right_shank.STL (< 200k faces)
    for name in ("left_shank.STL", "right_shank.STL"):
        raw_p = os.path.join(RAW_DIR, name)
        dst_p = os.path.join(MESH_DIR, name)
        if os.path.exists(raw_p):
            shutil.copy2(raw_p, dst_p)
            print(f"[RESTORE] {name} (lossless)")

    # 2. Remove duplicated pitch_link triangles from raw yaw_link.STL (exact match)
    p_yaw = np.array(data["links"]["yaw_link"]["origin_in_base"], dtype=float)
    p_pit = np.array(data["links"]["pitch_link"]["origin_in_base"], dtype=float)
    offset = (p_pit - p_yaw).astype(np.float32)

    yaw_raw = load_binary_stl(os.path.join(RAW_DIR, "yaw_link.STL"))
    pit_raw = load_binary_stl(os.path.join(RAW_DIR, "pitch_link.STL"))
    pit_key_set = set(tri_keys(pit_raw, offset))
    yaw_keys = tri_keys(yaw_raw)
    keep_mask = np.array([k not in pit_key_set for k in yaw_keys], dtype=bool)
    yaw_clean = yaw_raw[keep_mask]
    yaw_out = os.path.join(MESH_DIR, "yaw_link.STL")
    write_binary_stl(yaw_out, yaw_clean, "SLR yaw_link (pitch duplicates removed)")

    yaw_verts = np.stack([yaw_clean["v1"], yaw_clean["v2"], yaw_clean["v3"]], axis=1).reshape(-1, 3)
    yaw_vmin = yaw_verts.min(axis=0).tolist()
    yaw_vmax = yaw_verts.max(axis=0).tolist()
    print(f"[CLEAN]   yaw_link.STL: {len(yaw_raw)} -> {len(yaw_clean)} faces (removed {int((~keep_mask).sum())} pitch tris)")

    # 3. Subtract pitch_link mass & inertia from yaw_link via Parallel Axis Theorem (idempotent check)
    y = data["links"]["yaw_link"]
    p = data["links"]["pitch_link"]
    if not y.get("pitch_deduplicated", False):
        m_y = y["inertial"]["mass"]
        m_p = p["inertial"]["mass"]
        c_y = np.array(y["inertial"]["com_link"], dtype=float)
        p_in_y = p_pit - p_yaw
        c_p_in_y = p_in_y + np.array(p["inertial"]["com_link"], dtype=float)

        Iy_com = to_mat(y["inertial"]["inertia_link"])
        Ip_com = to_mat(p["inertial"]["inertia_link"])

        Iy_0 = Iy_com + m_y * (np.dot(c_y, c_y) * np.eye(3) - np.outer(c_y, c_y))
        Ip_0 = Ip_com + m_p * (np.dot(c_p_in_y, c_p_in_y) * np.eye(3) - np.outer(c_p_in_y, c_p_in_y))

        m_true = m_y - m_p
        c_true = (m_y * c_y - m_p * c_p_in_y) / m_true
        I_true_0 = Iy_0 - Ip_0
        I_true_com = I_true_0 - m_true * (np.dot(c_true, c_true) * np.eye(3) - np.outer(c_true, c_true))
        I_true_com = 0.5 * (I_true_com + I_true_com.T)
        eigs = np.sort(np.linalg.eigvalsh(I_true_com))
        tri = float(eigs[0] + eigs[1] - eigs[2])
        assert eigs[0] > 0 and tri > 0, f"Invalid subtracted inertia: eigs={eigs}, tri={tri}"

        y["inertial"]["mass"] = float(m_true)
        y["inertial"]["com_link"] = [float(x) for x in c_true]
        y["inertial"]["inertia_link"] = {
            "ixx": float(I_true_com[0, 0]),
            "ixy": float(I_true_com[0, 1]),
            "ixz": float(I_true_com[0, 2]),
            "iyy": float(I_true_com[1, 1]),
            "iyz": float(I_true_com[1, 2]),
            "izz": float(I_true_com[2, 2]),
        }
        y["inertial"]["eigs"] = [float(x) for x in eigs]
        y["inertial"]["triangle_margin"] = tri
        y["pitch_deduplicated"] = True
        print(f"[INERTIA] yaw_link mass: {m_y:.6f} -> {m_true:.6f} kg (valid=True)")

    y["mesh"] = "yaw_link.STL"
    y["stl_info"] = {
        "n_tris": int(len(yaw_clean)),
        "vmin": [float(x) for x in yaw_vmin],
        "vmax": [float(x) for x in yaw_vmax],
    }

    # 3b. Redistribute DM-J3507-2EC wheel motor mass/inertia:
    #     Total motor ~150g (Φ46x37.9mm); transfer ~30% (45g, R=20mm, L=15mm) rotating output flange/carrier/rotor
    #     from shank (stator ~105g) to wheel (rotor ~45g) via Parallel Axis Theorem.
    if not data["links"]["left_shank"].get("wheel_rotor_split", False):
        m_rot = 0.045
        R_rot = 0.020
        L_rot = 0.015
        I_rot_y = 0.5 * m_rot * R_rot**2
        I_rot_xz = m_rot * (3 * R_rot**2 + L_rot**2) / 12.0
        I_rot_com = np.diag([I_rot_xz, I_rot_y, I_rot_xz])

        def shift_inertia(I_com, m, d):
            return I_com + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))

        for side in ("left", "right"):
            sh = data["links"][f"{side}_shank"]
            wh = data["links"][f"{side}_wheel"]
            p_sh = np.array(sh["origin_in_base"], dtype=float)
            p_wh = np.array(wh["origin_in_base"], dtype=float)
            wh_in_sh = p_wh - p_sh
            y_sh_mid = 0.5 * (sh["stl_info"]["vmin"][1] + sh["stl_info"]["vmax"][1])
            p_rot_in_sh = np.array([wh_in_sh[0], y_sh_mid, wh_in_sh[2]])
            p_rot_in_wh = p_rot_in_sh - wh_in_sh

            # Subtract rotating part from shank
            m_sh = sh["inertial"]["mass"]
            c_sh = np.array(sh["inertial"]["com_link"], dtype=float)
            I_sh_0 = shift_inertia(to_mat(sh["inertial"]["inertia_link"]), m_sh, c_sh)
            I_rot_sh_0 = shift_inertia(I_rot_com, m_rot, p_rot_in_sh)
            m_sh_new = m_sh - m_rot
            c_sh_new = (m_sh * c_sh - m_rot * p_rot_in_sh) / m_sh_new
            I_sh_new = (I_sh_0 - I_rot_sh_0) - m_sh_new * (np.dot(c_sh_new, c_sh_new) * np.eye(3) - np.outer(c_sh_new, c_sh_new))
            I_sh_new = 0.5 * (I_sh_new + I_sh_new.T)
            eigs_sh = np.sort(np.linalg.eigvalsh(I_sh_new))
            tri_sh = float(eigs_sh[0] + eigs_sh[1] - eigs_sh[2])
            assert eigs_sh[0] > 0 and tri_sh > 0

            # Add rotating part to wheel
            m_wh = wh["inertial"]["mass"]
            c_wh = np.array(wh["inertial"]["com_link"], dtype=float)
            I_wh_0 = shift_inertia(to_mat(wh["inertial"]["inertia_link"]), m_wh, c_wh)
            I_rot_wh_0 = shift_inertia(I_rot_com, m_rot, p_rot_in_wh)
            m_wh_new = m_wh + m_rot
            c_wh_new = (m_wh * c_wh + m_rot * p_rot_in_wh) / m_wh_new
            I_wh_new = (I_wh_0 + I_rot_wh_0) - m_wh_new * (np.dot(c_wh_new, c_wh_new) * np.eye(3) - np.outer(c_wh_new, c_wh_new))
            I_wh_new = 0.5 * (I_wh_new + I_wh_new.T)
            eigs_wh = np.sort(np.linalg.eigvalsh(I_wh_new))
            tri_wh = float(eigs_wh[0] + eigs_wh[1] - eigs_wh[2])
            assert eigs_wh[0] > 0 and tri_wh > 0

            for lk_obj, m_n, c_n, I_n, e_n, t_n in (
                (sh, m_sh_new, c_sh_new, I_sh_new, eigs_sh, tri_sh),
                (wh, m_wh_new, c_wh_new, I_wh_new, eigs_wh, tri_wh),
            ):
                lk_obj["inertial"]["mass"] = float(m_n)
                lk_obj["inertial"]["com_link"] = [float(x) for x in c_n]
                lk_obj["inertial"]["inertia_link"] = {
                    "ixx": float(I_n[0, 0]), "ixy": float(I_n[0, 1]), "ixz": float(I_n[0, 2]),
                    "iyy": float(I_n[1, 1]), "iyz": float(I_n[1, 2]), "izz": float(I_n[2, 2]),
                }
                lk_obj["inertial"]["eigs"] = [float(x) for x in e_n]
                lk_obj["inertial"]["triangle_margin"] = t_n
                lk_obj["wheel_rotor_split"] = True
            print(f"[ROTOR]   {side}: shank {m_sh:.4f}->{m_sh_new:.4f} kg, wheel {m_wh:.4f}->{m_wh_new:.4f} kg (valid=True)")

    # 4. Convert >200k-face meshes (base_link, pitch_link) to lossless OBJ for MuJoCo
    for lname in ("base_link", "pitch_link"):
        raw_stl = os.path.join(RAW_DIR, f"{lname}.STL")
        out_obj = os.path.join(MESH_DIR, f"{lname}.obj")
        old_stl = os.path.join(MESH_DIR, f"{lname}.STL")
        n_tris, n_verts = write_lossless_obj(raw_stl, out_obj)
        if os.path.exists(old_stl):
            os.remove(old_stl)
        data["links"][lname]["mesh"] = f"{lname}.obj"
        print(f"[OBJ]     {lname}.obj: {n_tris} faces, {n_verts} verts (lossless, 0 decimation)")

    with open(DATA_JSON, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    print(f"[SAVED]   {DATA_JSON}")

    # 5. Also deduplicate ModelPreURDF/parsed_links.json for future SolidWorks re-exports
    if os.path.exists(PARSED_JSON):
        with open(PARSED_JSON, "r", encoding="utf-8") as f:
            pl = json.load(f)
        pit_set = set(pl.get("pitch_link", []))
        pit_prefixes = {c.split("/")[0] for c in pit_set if "/" in c}
        before = len(pl.get("yaw_link", []))
        pl["yaw_link"] = [c for c in pl.get("yaw_link", []) if c not in pit_set and c not in pit_prefixes]
        after = len(pl["yaw_link"])
        if after != before:
            with open(PARSED_JSON, "w", encoding="utf-8") as f:
                json.dump(pl, f, indent=2, ensure_ascii=False)
            print(f"[PARSED]  Updated {PARSED_JSON}: yaw_link components {before} -> {after}")


if __name__ == "__main__":
    main()
