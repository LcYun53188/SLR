import json
import os
import xml.etree.ElementTree as ET
from xml.dom import minidom
import numpy as np

DESC_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA_JSON = os.path.join(DESC_DIR, "config", "export_data.json")
URDF_PATH = os.path.join(DESC_DIR, "urdf", "slr_robot.urdf")
MJCF_DIR = os.path.join(DESC_DIR, "mjcf")
MJCF_PATH = os.path.join(MJCF_DIR, "slr_robot.xml")
SCENE_PATH = os.path.join(MJCF_DIR, "scene.xml")

# Kinematic tree: (child, parent, joint_name, joint_type, axis, limits_or_None)
# Mechanical limits:
# - hip & crank: continuous 360 deg (slip ring on hip shaft; whole leg clears chassis laterally)
# - knee / lever (-0.75..0.44 rad): upper limit (+25.2 deg, L0_max ~ 0.2095 m) matches physical stop lug on thigh
JOINTS = [
    ("left_thigh",       "base_link",  "left_hip_joint",         "continuous", (0, 1, 0), None),
    ("left_shank",       "left_thigh", "left_knee_joint",        "revolute",   (0, 1, 0), (-0.75, 0.44)),
    ("left_wheel",       "left_shank", "left_wheel_joint",       "continuous", (0, 1, 0), None),
    ("left_lever",       "left_thigh", "left_lever_joint",       "revolute",   (0, 1, 0), (-0.75, 0.44)),
    ("left_upper_short", "left_lever", "left_upper_short_joint", "continuous", (0, 1, 0), None),
    ("left_crank",       "base_link",  "left_crank_joint",       "continuous", (0, 1, 0), None),
    ("left_lower_short", "left_crank", "left_lower_short_joint", "continuous", (0, 1, 0), None),

    ("right_thigh",       "base_link",   "right_hip_joint",         "continuous", (0, 1, 0), None),
    ("right_shank",       "right_thigh", "right_knee_joint",        "revolute",   (0, 1, 0), (-0.75, 0.44)),
    ("right_wheel",       "right_shank", "right_wheel_joint",       "continuous", (0, 1, 0), None),
    ("right_lever",       "right_thigh", "right_lever_joint",       "revolute",   (0, 1, 0), (-0.75, 0.44)),
    ("right_upper_short", "right_lever", "right_upper_short_joint", "continuous", (0, 1, 0), None),
    ("right_crank",       "base_link",   "right_crank_joint",       "continuous", (0, 1, 0), None),
    ("right_lower_short", "right_crank", "right_lower_short_joint", "continuous", (0, 1, 0), None),

    ("yaw_link",   "base_link", "yaw_joint",   "continuous", (0, 0, 1), None),
    ("pitch_link", "yaw_link",  "pitch_joint", "revolute",   (0, 1, 0), (-0.60, 0.26)),
]

# Actuators: (motor_name, joint_name, ctrlrange, urdf_effort, urdf_velocity)
# Hardware specs:
# - DM-J4310-2EC V1.1 (10:1 internal, 1:1 chain): rated 3 Nm, peak 7 Nm, no-load 200 rpm (20.94 rad/s)
# - DM-J3507-2EC (7:1 internal): rated 0.8 Nm, peak 3 Nm, no-load 460 rpm (48.17 rad/s)
# - Yaw (GM3510 + 2:1 spur gear): stall/peak ~0.8 Nm output, ~62.8 rad/s
# - Pitch (MS3008v2 / gimbal drive): peak ~0.3 Nm output, ~120 rad/s
MOTORS = [
    ("left_hip_motor",    "left_hip_joint",    "-7 7",     7.0, 20.94),
    ("left_crank_motor",  "left_crank_joint",  "-7 7",     7.0, 20.94),
    ("left_wheel_motor",  "left_wheel_joint",  "-3 3",     3.0, 48.17),
    ("right_hip_motor",   "right_hip_joint",   "-7 7",     7.0, 20.94),
    ("right_crank_motor", "right_crank_joint", "-7 7",     7.0, 20.94),
    ("right_wheel_motor", "right_wheel_joint", "-3 3",     3.0, 48.17),
    ("yaw_motor",         "yaw_joint",         "-0.8 0.8", 0.8, 62.83),
    ("pitch_motor",       "pitch_joint",       "-0.3 0.3", 0.3, 120.0),
]

# Joint dynamics: (damping [N*m*s/rad], armature [kg*m^2])
# - DM-J4310-2EC V1.1: Ir = 1.8e-5 kg*m^2, N=10, chain=1:1 -> armature = Ir * N^2 = 0.0018
# - DM-J3507-2EC: Ir ~ 8e-6 kg*m^2, N=7 -> armature = Ir * N^2 ~ 0.0004
# - Yaw (GM3510 + 2:1): Ir ~ 2.5e-5 kg*m^2, N=2 -> armature = Ir * N^2 = 0.0001
# - Pitch (MS3008v2): Ir = 3.5e-6 kg*m^2 + linkage -> armature = 0.00005
# - Passive ball-bearing joints (knee, lever, upper/lower_short): low damping & minimal armature
JOINT_DYNAMICS = {
    "left_hip_joint":    (0.05,  0.0018),
    "left_crank_joint":  (0.05,  0.0018),
    "right_hip_joint":   (0.05,  0.0018),
    "right_crank_joint": (0.05,  0.0018),
    "left_wheel_joint":  (0.01,  0.0004),
    "right_wheel_joint": (0.01,  0.0004),
    "yaw_joint":         (0.01,  0.0001),
    "pitch_joint":       (0.005, 0.00005),
}
PASSIVE_JOINT_DYNAMICS = (0.001, 0.00005)

# Chassis bottom guide wheels (fixed low-friction cylinders in base_link frame):
# (name, pos_xyz [m], radius [m], width [m], add_visual)
# - Middle pair: D=20 mm (r=10 mm), W=22 mm, center at x=0, y=±46 mm, z=-12.00 mm (14.33 mm below corner wheels)
#   (visual geometry already exists in base_link.obj via 导轮包胶-1/-3)
# - Corner 4 wheels (front/rear, left/right): D=18 mm (r=9 mm), W=5 mm,
#   mounted in ear bracket holes at x=±95.34 mm, y=±45.5 mm, z=+2.33 mm
#   (missing from base_link.obj because CAD bearings were suppressed; visual cylinders added here)
GUIDE_WHEEL_FRICTION = "0.05 0.002 0.0001"
CHASSIS_GUIDE_WHEELS = [
    ("mid_guide_wheel_left",   ( 0.000000,  0.046000, -0.012000), 0.010000, 0.022000, False),
    ("mid_guide_wheel_right",  ( 0.000000, -0.046000, -0.012000), 0.010000, 0.022000, False),
    ("front_left_guide_wheel", ( 0.095340,  0.045500,  0.002330), 0.009000, 0.005000, True),
    ("front_right_guide_wheel",( 0.095340, -0.045500,  0.002330), 0.009000, 0.005000, True),
    ("rear_left_guide_wheel",  (-0.095340,  0.045500,  0.002330), 0.009000, 0.005000, True),
    ("rear_right_guide_wheel", (-0.095340, -0.045500,  0.002330), 0.009000, 0.005000, True),
]

# Shank knee-corner guide wheels (fixed low-friction cylinders in left_shank / right_shank frame):
# Mounted on the outer side of the 5 mm shank plate (base |Y| in [107.9, 114.9] mm, center |Y|=111.4 mm)
# through the remaining D=5.2 mm hole at shank-local (x=-14.894 mm, z=+10.687 mm);
# D=18 mm (r=9 mm), W=7 mm (missing from shank STL because CAD bearing was suppressed).
SHANK_GUIDE_WHEELS = {
    "left_shank":  ("left_knee_guide_wheel",  (-0.014894, -0.010733, 0.010687), 0.009000, 0.007000),
    "right_shank": ("right_knee_guide_wheel", (-0.014894,  0.009511, 0.010687), 0.009000, 0.007000),
}

# Material & function-based color palette:
# (material_name, rgba, specular, shininess, reflectance)
MATERIALS = {
    "chassis":  ("mat_chassis",       "0.18 0.20 0.24 1", "0.25", "0.35", "0.05"),  # 碳板/深色阳极底盘
    "thigh":    ("mat_thigh_alu",     "0.22 0.45 0.72 1", "0.65", "0.60", "0.15"),  # 阳极蓝 CNC 铝大腿
    "shank":    ("mat_shank_alu",     "0.62 0.66 0.70 1", "0.70", "0.65", "0.18"),  # 本色钛灰 CNC 铝小腿
    "wheel":    ("mat_wheel_rubber",  "0.10 0.10 0.11 1", "0.05", "0.05", "0.00"),  # 哑光橡胶轮
    "crank":    ("mat_crank_drive",   "0.86 0.44 0.12 1", "0.60", "0.55", "0.12"),  # 阳极橙 主动驱动曲柄
    "lever":    ("mat_lever_link",    "0.16 0.60 0.56 1", "0.55", "0.50", "0.10"),  # 阳极青 闭链长连杆
    "short":    ("mat_short_rod",     "0.84 0.87 0.90 1", "0.85", "0.80", "0.25"),  # 亮银抛光 闭链短杆
    "yaw":      ("mat_yaw_turret",    "0.16 0.26 0.40 1", "0.35", "0.40", "0.08"),  # 深海蓝 云台 Yaw 基座
    "pitch":    ("mat_pitch_payload", "0.74 0.20 0.22 1", "0.45", "0.50", "0.10"),  # 阳极红 云台 Pitch 发射机构
}


def link_material_key(lname: str) -> str:
    if lname == "base_link":
        return "chassis"
    if "thigh" in lname:
        return "thigh"
    if "shank" in lname:
        return "shank"
    if "wheel" in lname:
        return "wheel"
    if "crank" in lname:
        return "crank"
    if "lever" in lname:
        return "lever"
    if "short" in lname:
        return "short"
    if "yaw" in lname:
        return "yaw"
    if "pitch" in lname:
        return "pitch"
    return "chassis"


def fmt_vec(v):
    return " ".join(f"{float(x):.6f}" for x in v)


def pretty_xml(elem):
    rough = ET.tostring(elem, encoding="utf-8")
    return minidom.parseString(rough).toprettyxml(indent="  ", encoding="utf-8").decode("utf-8")


def build_urdf(data):
    links = data["links"]
    robot = ET.Element("robot", name="slr_robot")

    # MuJoCo extension so direct URDF import preserves visual meshes and paths
    mj_ext = ET.SubElement(robot, "mujoco")
    ET.SubElement(
        mj_ext,
        "compiler",
        meshdir="../meshes",
        balanceinertia="true",
        discardvisual="false",
        fusestatic="false",
    )

    # Add all links
    for lname, info in links.items():
        lk = ET.SubElement(robot, "link", name=lname)
        inert = info["inertial"]
        it = ET.SubElement(lk, "inertial")
        ET.SubElement(it, "origin", xyz=fmt_vec(inert["com_link"]), rpy="0 0 0")
        ET.SubElement(it, "mass", value=f"{inert['mass']:.6f}")
        I = inert["inertia_link"]
        ET.SubElement(
            it,
            "inertia",
            ixx=f"{I['ixx']:.8e}",
            ixy=f"{I['ixy']:.8e}",
            ixz=f"{I['ixz']:.8e}",
            iyy=f"{I['iyy']:.8e}",
            iyz=f"{I['iyz']:.8e}",
            izz=f"{I['izz']:.8e}",
        )

        # Visual
        vis = ET.SubElement(lk, "visual")
        ET.SubElement(vis, "origin", xyz="0 0 0", rpy="0 0 0")
        geom = ET.SubElement(vis, "geometry")
        mesh_file = info.get("mesh", f"{lname}.STL")
        ET.SubElement(geom, "mesh", filename=f"../meshes/{mesh_file}")
        mat_name, rgba, _, _, _ = MATERIALS[link_material_key(lname)]
        mat = ET.SubElement(vis, "material", name=mat_name)
        ET.SubElement(mat, "color", rgba=rgba)

        if lname == "base_link":
            gw_mat_name, gw_rgba, _, _, _ = MATERIALS["wheel"]
            for gw_name, gw_pos, gw_r, gw_w, add_vis in CHASSIS_GUIDE_WHEELS:
                if add_vis:
                    gvis = ET.SubElement(lk, "visual")
                    ET.SubElement(gvis, "origin", xyz=fmt_vec(gw_pos), rpy="1.5707963 0 0")
                    gg = ET.SubElement(gvis, "geometry")
                    ET.SubElement(gg, "cylinder", radius=f"{gw_r:.6f}", length=f"{gw_w:.6f}")
                    gmat = ET.SubElement(gvis, "material", name=gw_mat_name)
                    ET.SubElement(gmat, "color", rgba=gw_rgba)
        elif lname in SHANK_GUIDE_WHEELS:
            gw_mat_name, gw_rgba, _, _, _ = MATERIALS["wheel"]
            _, gw_pos, gw_r, gw_w = SHANK_GUIDE_WHEELS[lname]
            gvis = ET.SubElement(lk, "visual")
            ET.SubElement(gvis, "origin", xyz=fmt_vec(gw_pos), rpy="1.5707963 0 0")
            gg = ET.SubElement(gvis, "geometry")
            ET.SubElement(gg, "cylinder", radius=f"{gw_r:.6f}", length=f"{gw_w:.6f}")
            gmat = ET.SubElement(gvis, "material", name=gw_mat_name)
            ET.SubElement(gmat, "color", rgba=gw_rgba)

        # Collision (primitive cylinder for wheels, box + guide wheels for base_link, box for other links)
        vmin = np.array(info["stl_info"]["vmin"], dtype=float)
        vmax = np.array(info["stl_info"]["vmax"], dtype=float)
        center = 0.5 * (vmin + vmax)
        size = np.maximum(vmax - vmin, 0.005)
        if "wheel" in lname:
            col = ET.SubElement(lk, "collision")
            radius = 0.25 * (size[0] + size[2])
            width = size[1]
            ET.SubElement(col, "origin", xyz=fmt_vec(center), rpy="1.5707963 0 0")
            cg = ET.SubElement(col, "geometry")
            ET.SubElement(cg, "cylinder", radius=f"{radius:.6f}", length=f"{width:.6f}")
        elif lname == "base_link":
            # Main chassis box clipped at z >= 0.0 so bottom support is governed by the 6 guide wheels
            main_vmin = np.array([vmin[0], max(vmin[1], -0.084), 0.0], dtype=float)
            main_vmax = np.array([vmax[0], min(vmax[1],  0.084), vmax[2]], dtype=float)
            main_center = 0.5 * (main_vmin + main_vmax)
            main_size = np.maximum(main_vmax - main_vmin, 0.005)
            col = ET.SubElement(lk, "collision")
            ET.SubElement(col, "origin", xyz=fmt_vec(main_center), rpy="0 0 0")
            cg = ET.SubElement(col, "geometry")
            ET.SubElement(cg, "box", size=fmt_vec(main_size))
            for gw_name, gw_pos, gw_r, gw_w, _ in CHASSIS_GUIDE_WHEELS:
                gcol = ET.SubElement(lk, "collision")
                ET.SubElement(gcol, "origin", xyz=fmt_vec(gw_pos), rpy="1.5707963 0 0")
                gcg = ET.SubElement(gcol, "geometry")
                ET.SubElement(gcg, "cylinder", radius=f"{gw_r:.6f}", length=f"{gw_w:.6f}")
        else:
            col = ET.SubElement(lk, "collision")
            ET.SubElement(col, "origin", xyz=fmt_vec(center), rpy="0 0 0")
            cg = ET.SubElement(col, "geometry")
            ET.SubElement(cg, "box", size=fmt_vec(size))
            if lname in SHANK_GUIDE_WHEELS:
                _, gw_pos, gw_r, gw_w = SHANK_GUIDE_WHEELS[lname]
                gcol = ET.SubElement(lk, "collision")
                ET.SubElement(gcol, "origin", xyz=fmt_vec(gw_pos), rpy="1.5707963 0 0")
                gcg = ET.SubElement(gcol, "geometry")
                ET.SubElement(gcg, "cylinder", radius=f"{gw_r:.6f}", length=f"{gw_w:.6f}")

    # Add all joints
    motor_by_joint = {jname: (effort, vel) for _, jname, _, effort, vel in MOTORS}
    for child, parent, jname, jtype, axis, limits in JOINTS:
        jt = ET.SubElement(robot, "joint", name=jname, type=jtype)
        p_orig = np.array(links[parent]["origin_in_base"], dtype=float)
        c_orig = np.array(links[child]["origin_in_base"], dtype=float)
        rel = c_orig - p_orig
        ET.SubElement(jt, "origin", xyz=fmt_vec(rel), rpy="0 0 0")
        ET.SubElement(jt, "parent", link=parent)
        ET.SubElement(jt, "child", link=child)
        ET.SubElement(jt, "axis", xyz=fmt_vec(axis))
        effort, vel = motor_by_joint.get(jname, (0.0, 50.0))
        if limits is not None:
            ET.SubElement(
                jt,
                "limit",
                lower=f"{limits[0]:.4f}",
                upper=f"{limits[1]:.4f}",
                effort=f"{effort:.2f}",
                velocity=f"{vel:.2f}",
            )
        damp, _ = JOINT_DYNAMICS.get(jname, PASSIVE_JOINT_DYNAMICS)
        ET.SubElement(jt, "dynamics", damping=f"{damp:.4f}", friction="0.0")

    os.makedirs(os.path.dirname(URDF_PATH), exist_ok=True)
    with open(URDF_PATH, "w", encoding="utf-8") as f:
        f.write(pretty_xml(robot))
    print(f"Wrote URDF -> {URDF_PATH}")


def build_mjcf(data):
    links = data["links"]
    anchors = data["anchors_in_base"]

    # Compute exact wheel bottom Z in base_link_cs so robot starts resting cleanly on ground z=0
    lw_orig = np.array(links["left_wheel"]["origin_in_base"], dtype=float)
    lw_vmin = np.array(links["left_wheel"]["stl_info"]["vmin"], dtype=float)
    wheel_bottom_z_in_base = lw_orig[2] + lw_vmin[2]
    init_base_z = -wheel_bottom_z_in_base + 0.002  # 2 mm clearance above ground

    mj = ET.Element("mujoco", model="slr_robot")
    ET.SubElement(mj, "compiler", angle="radian", meshdir="../meshes", autolimits="true")
    ET.SubElement(mj, "option", timestep="0.001", iterations="50", solver="Newton", tolerance="1e-10", gravity="0 0 -9.81")

    default = ET.SubElement(mj, "default")
    ET.SubElement(default, "joint", damping=f"{PASSIVE_JOINT_DYNAMICS[0]}", armature=f"{PASSIVE_JOINT_DYNAMICS[1]}")
    d_vis = ET.SubElement(default, "default", **{"class": "visual"})
    ET.SubElement(d_vis, "geom", type="mesh", contype="0", conaffinity="0", group="2")
    d_col = ET.SubElement(default, "default", **{"class": "collision"})
    ET.SubElement(d_col, "geom", group="3", rgba="0.2 0.7 0.2 0.35")

    asset = ET.SubElement(mj, "asset")
    for mat_name, rgba, spec, shin, refl in MATERIALS.values():
        ET.SubElement(
            asset,
            "material",
            name=mat_name,
            rgba=rgba,
            specular=spec,
            shininess=shin,
            reflectance=refl,
        )
    for lname, info in links.items():
        mesh_file = info.get("mesh", f"{lname}.STL")
        ET.SubElement(asset, "mesh", name=lname, file=mesh_file)

    # Build child map for recursive body tree
    children_map = {}
    joint_info = {}
    for child, parent, jname, jtype, axis, limits in JOINTS:
        children_map.setdefault(parent, []).append(child)
        joint_info[child] = (parent, jname, jtype, axis, limits)

    worldbody = ET.SubElement(mj, "worldbody")

    def add_body(parent_elem, lname, is_root=False):
        info = links[lname]
        if is_root:
            pos = [0.0, 0.0, init_base_z]
        else:
            parent_name = joint_info[lname][0]
            pos = (np.array(info["origin_in_base"]) - np.array(links[parent_name]["origin_in_base"])).tolist()

        body = ET.SubElement(parent_elem, "body", name=lname, pos=fmt_vec(pos))
        if is_root:
            ET.SubElement(body, "freejoint", name="root")
            # Chassis IMU (DM-MC02 U18 BMI088): +51.58 mm forward (+X), +15.42 mm above (+Z) hip axis (Z_hip=82.813 mm)
            hip_z = float(links["left_thigh"]["origin_in_base"][2])
            ET.SubElement(
                body,
                "site",
                name="imu",
                pos=f"0.051580 0.000000 {hip_z + 0.015420:.6f}",
                size="0.008",
                rgba="1 0.2 0.2 0.8",
            )
        else:
            _, jname, jtype, axis, limits = joint_info[lname]
            j_attrs = {"name": jname, "type": "hinge", "axis": fmt_vec(axis)}
            if limits is not None:
                j_attrs["limited"] = "true"
                j_attrs["range"] = f"{limits[0]:.4f} {limits[1]:.4f}"
                j_attrs["solreflimit"] = "0.004 1"
                j_attrs["solimplimit"] = "0.95 0.99 0.001"
            if jname in JOINT_DYNAMICS:
                damp, arm = JOINT_DYNAMICS[jname]
                j_attrs["damping"] = f"{damp}"
                j_attrs["armature"] = f"{arm}"
            ET.SubElement(body, "joint", **j_attrs)
            if lname == "pitch_link":
                # Gimbal IMU mounted 13.5 mm directly above pitch axis, centered laterally (world Y=0), +X fwd, +Z up
                y_center_local = -float(info["origin_in_base"][1])
                ET.SubElement(
                    body,
                    "site",
                    name="gimbal_imu",
                    pos=f"0.000000 {y_center_local:.6f} 0.013500",
                    size="0.008",
                    rgba="0.2 0.8 1 0.8",
                )

        # Inertial (MuJoCo fullinertia order: Ixx Iyy Izz Ixy Ixz Iyz)
        inert = info["inertial"]
        I = inert["inertia_link"]
        full_i = f"{I['ixx']:.8e} {I['iyy']:.8e} {I['izz']:.8e} {I['ixy']:.8e} {I['ixz']:.8e} {I['iyz']:.8e}"
        ET.SubElement(
            body,
            "inertial",
            pos=fmt_vec(inert["com_link"]),
            mass=f"{inert['mass']:.6f}",
            fullinertia=full_i,
        )

        # Visual mesh with material- and function-based appearance
        mat_name = MATERIALS[link_material_key(lname)][0]
        ET.SubElement(body, "geom", **{"class": "visual", "mesh": lname, "material": mat_name})

        # Simplified collision geom
        vmin = np.array(info["stl_info"]["vmin"], dtype=float)
        vmax = np.array(info["stl_info"]["vmax"], dtype=float)
        center = 0.5 * (vmin + vmax)
        half_size = np.maximum(0.5 * (vmax - vmin), 0.003)
        if "wheel" in lname:
            radius = 0.5 * (half_size[0] + half_size[2])
            half_w = half_size[1]
            # Cylinder Z-axis -> Y-axis via euler="1.5707963 0 0"
            ET.SubElement(
                body,
                "geom",
                **{
                    "class": "collision",
                    "name": f"{lname}_col",
                    "type": "cylinder",
                    "pos": fmt_vec(center),
                    "euler": "1.5707963 0 0",
                    "size": f"{radius:.6f} {half_w:.6f}",
                    "friction": "1.2 0.005 0.0001",
                },
            )
        elif lname in ("left_thigh", "right_thigh"):
            side = "left" if lname.startswith("left") else "right"
            knee_rel = np.array(links[f"{side}_shank"]["origin_in_base"], dtype=float) - np.array(info["origin_in_base"], dtype=float)
            y_mid = float(center[1])
            ET.SubElement(
                body,
                "geom",
                **{
                    "class": "collision",
                    "name": f"{lname}_col",
                    "type": "capsule",
                    "fromto": f"0.000000 {y_mid:.6f} 0.000000 {knee_rel[0]:.6f} {y_mid:.6f} {knee_rel[2]:.6f}",
                    "size": "0.012000",
                    "friction": "0.8 0.005 0.0001",
                },
            )
        elif lname in ("left_shank", "right_shank"):
            side = "left" if lname.startswith("left") else "right"
            wheel_rel = np.array(links[f"{side}_wheel"]["origin_in_base"], dtype=float) - np.array(info["origin_in_base"], dtype=float)
            y_mid = float(center[1])
            ET.SubElement(
                body,
                "geom",
                **{
                    "class": "collision",
                    "name": f"{lname}_col",
                    "type": "capsule",
                    "fromto": f"0.000000 {y_mid:.6f} 0.000000 {wheel_rel[0]:.6f} {y_mid:.6f} {wheel_rel[2]:.6f}",
                    "size": "0.020000",
                    "friction": "0.8 0.005 0.0001",
                },
            )
            gw_name, gw_pos, gw_r, gw_w = SHANK_GUIDE_WHEELS[lname]
            half_w = 0.5 * gw_w
            gw_mat_name = MATERIALS["wheel"][0]
            ET.SubElement(
                body,
                "geom",
                **{
                    "class": "visual",
                    "name": f"{gw_name}_vis",
                    "type": "cylinder",
                    "pos": fmt_vec(gw_pos),
                    "euler": "1.5707963 0 0",
                    "size": f"{gw_r:.6f} {half_w:.6f}",
                    "material": gw_mat_name,
                },
            )
            ET.SubElement(
                body,
                "geom",
                **{
                    "class": "collision",
                    "name": f"{gw_name}_col",
                    "type": "cylinder",
                    "pos": fmt_vec(gw_pos),
                    "euler": "1.5707963 0 0",
                    "size": f"{gw_r:.6f} {half_w:.6f}",
                    "friction": GUIDE_WHEEL_FRICTION,
                },
            )
        elif lname in ("base_link", "yaw_link", "pitch_link"):
            box_center = center.copy()
            box_half = half_size.copy()
            if lname == "base_link":
                # Keep chassis collision hull within main body (|Y| <= 84 mm) and above main bottom plate (Z >= 0)
                # so ground contact when legs are unpowered is accurately governed by the 6 bottom guide wheels.
                box_half[1] = min(box_half[1], 0.084)
                z_min_main = 0.0
                z_max_main = float(vmax[2])
                box_center[2] = 0.5 * (z_min_main + z_max_main)
                box_half[2] = 0.5 * (z_max_main - z_min_main)
            ET.SubElement(
                body,
                "geom",
                **{
                    "class": "collision",
                    "name": f"{lname}_col",
                    "type": "box",
                    "pos": fmt_vec(box_center),
                    "size": fmt_vec(box_half),
                },
            )
            if lname == "base_link":
                gw_mat_name = MATERIALS["wheel"][0]
                for gw_name, gw_pos, gw_r, gw_w, add_vis in CHASSIS_GUIDE_WHEELS:
                    half_w = 0.5 * gw_w
                    if add_vis:
                        ET.SubElement(
                            body,
                            "geom",
                            **{
                                "class": "visual",
                                "name": f"{gw_name}_vis",
                                "type": "cylinder",
                                "pos": fmt_vec(gw_pos),
                                "euler": "1.5707963 0 0",
                                "size": f"{gw_r:.6f} {half_w:.6f}",
                                "material": gw_mat_name,
                            },
                        )
                    ET.SubElement(
                        body,
                        "geom",
                        **{
                            "class": "collision",
                            "name": f"{gw_name}_col",
                            "type": "cylinder",
                            "pos": fmt_vec(gw_pos),
                            "euler": "1.5707963 0 0",
                            "size": f"{gw_r:.6f} {half_w:.6f}",
                            "friction": GUIDE_WHEEL_FRICTION,
                        },
                    )

        for ch in children_map.get(lname, []):
            add_body(body, ch, is_root=False)

    add_body(worldbody, "base_link", is_root=True)

    # Closed-loop equality constraints (2 per leg)
    eq = ET.SubElement(mj, "equality")
    loop_defs = [
        ("left_loop1",  "left_lever",  "left_lower_short", "left_loop1_anchor"),
        ("left_loop2",  "left_shank",  "left_upper_short", "left_loop2_anchor"),
        ("right_loop1", "right_lever", "right_lower_short", "right_loop1_anchor"),
        ("right_loop2", "right_shank", "right_upper_short", "right_loop2_anchor"),
    ]
    for name, b1, b2, aname in loop_defs:
        a_base = np.array(anchors[aname], dtype=float)
        b1_base = np.array(links[b1]["origin_in_base"], dtype=float)
        anchor_in_b1 = a_base - b1_base
        ET.SubElement(
            eq,
            "connect",
            name=name,
            body1=b1,
            body2=b2,
            anchor=fmt_vec(anchor_in_b1),
            solref="0.004 1",
            solimp="0.95 0.99 0.001",
        )

    # Contact exclusions between adjacent / closed-loop bodies
    # (base_link_col is narrowed to |Y|<=84 mm, so wheel/shank collisions with chassis remain active)
    contact = ET.SubElement(mj, "contact")
    excludes = [
        ("base_link", "yaw_link"),
        ("yaw_link", "pitch_link"),
        ("base_link", "pitch_link"),
    ]
    for b1, b2 in excludes:
        ET.SubElement(contact, "exclude", body1=b1, body2=b2)

    # Actuators (6 chassis/leg motors + 2 gimbal motors)
    act = ET.SubElement(mj, "actuator")
    for mname, jname, cr, _, _ in MOTORS:
        ET.SubElement(act, "motor", name=mname, joint=jname, ctrllimited="true", ctrlrange=cr)

    # Sensors (Chassis IMU on base_link + Gimbal IMU on pitch_link + 8 joint encoders)
    sensor = ET.SubElement(mj, "sensor")
    ET.SubElement(sensor, "framequat", name="imu_quat", objtype="site" , objname="imu")
    ET.SubElement(sensor, "gyro", name="imu_gyro", site="imu")
    ET.SubElement(sensor, "accelerometer", name="imu_acc", site="imu")
    ET.SubElement(sensor, "framequat", name="gimbal_imu_quat", objtype="site", objname="gimbal_imu")
    ET.SubElement(sensor, "gyro", name="gimbal_imu_gyro", site="gimbal_imu")
    ET.SubElement(sensor, "accelerometer", name="gimbal_imu_acc", site="gimbal_imu")
    for _, jname, _, _, _ in MOTORS:
        ET.SubElement(sensor, "jointpos", name=f"{jname}_pos", joint=jname)
        ET.SubElement(sensor, "jointvel", name=f"{jname}_vel", joint=jname)

    # Keyframe for clean reset to standing pose
    qpos_home = [0.0, 0.0, init_base_z, 1.0, 0.0, 0.0, 0.0] + [0.0] * len(JOINTS)
    kf = ET.SubElement(mj, "keyframe")
    ET.SubElement(kf, "key", name="home", qpos=" ".join(f"{x:.6f}" for x in qpos_home))

    os.makedirs(MJCF_DIR, exist_ok=True)
    with open(MJCF_PATH, "w", encoding="utf-8") as f:
        f.write(pretty_xml(mj))
    print(f"Wrote MJCF -> {MJCF_PATH} (init_base_z={init_base_z:.4f} m)")

    # Write ready-to-launch scene.xml with floor, lighting, and camera framing
    scene = ET.Element("mujoco", model="slr_scene")
    ET.SubElement(scene, "include", file="slr_robot.xml")
    ET.SubElement(scene, "statistic", center="0 0 0.22", extent="0.6")
    vis = ET.SubElement(scene, "visual")
    ET.SubElement(vis, "headlight", diffuse="0.6 0.6 0.6", ambient="0.3 0.3 0.3", specular="0 0 0")
    ET.SubElement(vis, "rgba", haze="0.15 0.25 0.35 1")
    ET.SubElement(vis, "global", azimuth="135", elevation="-20")
    s_asset = ET.SubElement(scene, "asset")
    ET.SubElement(s_asset, "texture", type="skybox", builtin="gradient", rgb1="0.3 0.5 0.7", rgb2="0 0 0", width="512", height="3072")
    ET.SubElement(s_asset, "texture", name="grid", type="2d", builtin="checker", rgb1=".2 .3 .4", rgb2=".1 .15 .2", width="512", height="512", mark="edge", markrgb=".8 .8 .8")
    ET.SubElement(s_asset, "material", name="grid", texture="grid", texrepeat="8 8", texuniform="true", reflectance="0.2")
    s_wb = ET.SubElement(scene, "worldbody")
    ET.SubElement(s_wb, "light", pos="0 0 2.5", dir="0 0 -1", directional="true")
    ET.SubElement(s_wb, "geom", name="floor", type="plane", size="0 0 0.05", material="grid")
    with open(SCENE_PATH, "w", encoding="utf-8") as f:
        f.write(pretty_xml(scene))
    print(f"Wrote MuJoCo Scene -> {SCENE_PATH}")


def main():
    with open(DATA_JSON, "r", encoding="utf-8") as f:
        data = json.load(f)
    build_urdf(data)
    build_mjcf(data)


if __name__ == "__main__":
    main()
