"""
SLR Headless Model Physical Sanity Check (Phase 1).

Validates slr_description/mjcf/scene.xml without modifying any physics parameters:
1. Native MuJoCo 4.2.0 compile.exe & testspeed.exe verification (if available).
2. Python `mujoco` headless rollout (zero-torque drop from home keyframe):
   - Total mass & actuator ctrlrange audit
   - Closed-loop `connect` constraint residual (left/right_loop1/2)
   - Contact count & base height / attitude evolution
   - Exports JSON metrics + PNG waveform plot to slr_sim/results/
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
SCENE_XML = ROOT_DIR / "slr_description" / "mjcf" / "scene.xml"
RESULTS_DIR = ROOT_DIR / "slr_sim" / "results"
DEFAULT_MUJOCO_DIR = Path(os.environ.get("MUJOCO_HOME", r"E:\Program Files\mujoco-4.2.0"))

EXPECTED_CTRLRANGE = {
    "left_hip_motor": (-7.0, 7.0),
    "left_crank_motor": (-7.0, 7.0),
    "left_wheel_motor": (-3.0, 3.0),
    "right_hip_motor": (-7.0, 7.0),
    "right_crank_motor": (-7.0, 7.0),
    "right_wheel_motor": (-3.0, 3.0),
    "yaw_motor": (-0.8, 0.8),
    "pitch_motor": (-0.3, 0.3),
}

LOOP_NAMES = ("left_loop1", "left_loop2", "right_loop1", "right_loop2")


def run_native_checks(scene_xml: Path, mujoco_dir: Path) -> dict:
    """Run MuJoCo 4.2.0 native compile.exe and testspeed.exe."""
    out: dict = {"mujoco_dir": str(mujoco_dir), "compile_ok": False, "testspeed_ok": False}
    compile_exe = mujoco_dir / "bin" / "compile.exe"
    testspeed_exe = mujoco_dir / "bin" / "testspeed.exe"

    if compile_exe.exists():
        with tempfile.TemporaryDirectory() as tmpdir:
            mjb_path = Path(tmpdir) / "scene.mjb"
            proc = subprocess.run(
                [str(compile_exe), str(scene_xml), str(mjb_path)],
                capture_output=True,
                text=True,
                check=False,
            )
            out["compile_ok"] = proc.returncode == 0 and mjb_path.exists()
            out["compile_stdout"] = proc.stdout.strip()
            out["compile_stderr"] = proc.stderr.strip()
    else:
        out["compile_stderr"] = f"compile.exe not found at {compile_exe}"

    if testspeed_exe.exists():
        proc = subprocess.run(
            [str(testspeed_exe), "--nstep=1000", "--nthread=1", "--noisestd=0", "--format=json", str(scene_xml)],
            capture_output=True,
            text=True,
            check=False,
        )
        out["testspeed_ok"] = proc.returncode == 0 and "Error" not in proc.stdout
        try:
            out["testspeed_metrics"] = json.loads(proc.stdout)
        except Exception:
            out["testspeed_stdout"] = proc.stdout.strip()
        out["testspeed_stderr"] = proc.stderr.strip()
    else:
        out["testspeed_stderr"] = f"testspeed.exe not found at {testspeed_exe}"

    return out


def quat_wxyz_to_euler_zyx(q) -> tuple[float, float, float]:
    """Convert quaternion [w, x, y, z] to intrinsic ZYX (yaw, pitch, roll) in rad."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return yaw, pitch, roll


def compute_loop_residuals_m(model, data) -> dict[str, float]:
    """Compute 3D Euclidean position residual [m] for each connect equality constraint."""
    import numpy as np

    residuals: dict[str, float] = {}
    for eq_id in range(model.neq):
        name = model.equality(eq_id).name
        if name not in LOOP_NAMES:
            continue
        b1 = int(model.eq_obj1id[eq_id])
        b2 = int(model.eq_obj2id[eq_id])
        anchor1_local = model.eq_data[eq_id, 0:3]
        anchor2_local = model.eq_data[eq_id, 3:6]

        p1 = data.xpos[b1] + data.xmat[b1].reshape(3, 3) @ anchor1_local
        p2 = data.xpos[b2] + data.xmat[b2].reshape(3, 3) @ anchor2_local
        residuals[name] = float(np.linalg.norm(p1 - p2))
    return residuals


def run_python_mujoco_check(scene_xml: Path, duration_s: float, results_dir: Path) -> dict:
    """Run headless rollout with Python mujoco package and generate KPI + PNG."""
    import mujoco
    import numpy as np

    model = mujoco.MjModel.from_xml_path(str(scene_xml))
    data = mujoco.MjData(model)

    # Reset to home keyframe if present
    key_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    if key_id >= 0:
        mujoco.mj_resetDataKeyframe(model, data, key_id)
    mujoco.mj_forward(model, data)

    # Audit ctrlrange against hardware limits
    ctrlrange_audit = {}
    ctrlrange_all_match = True
    for act_id in range(model.nu):
        name = model.actuator(act_id).name
        lo, hi = float(model.actuator_ctrlrange[act_id, 0]), float(model.actuator_ctrlrange[act_id, 1])
        expected = EXPECTED_CTRLRANGE.get(name)
        matched = expected is not None and abs(lo - expected[0]) < 1e-6 and abs(hi - expected[1]) < 1e-6
        ctrlrange_audit[name] = {"actual": [lo, hi], "expected": list(expected) if expected else None, "match": matched}
        if not matched:
            ctrlrange_all_match = False

    dt = float(model.opt.timestep)
    n_steps = int(round(duration_s / dt))
    imu_quat_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_quat")
    imu_quat_adr = int(model.sensor_adr[imu_quat_id])

    t_hist = np.zeros(n_steps)
    z_hist = np.zeros(n_steps)
    pitch_hist = np.zeros(n_steps)
    roll_hist = np.zeros(n_steps)
    max_res_mm_hist = np.zeros(n_steps)
    ncon_hist = np.zeros(n_steps, dtype=int)

    home_res = compute_loop_residuals_m(model, data)
    max_res_per_loop_mm = {k: v * 1000.0 for k, v in home_res.items()}
    nan_detected = False

    for k in range(n_steps):
        data.ctrl[:] = 0.0
        mujoco.mj_step(model, data)

        if not np.all(np.isfinite(data.qpos)) or not np.all(np.isfinite(data.qvel)):
            nan_detected = True
            break

        t_hist[k] = data.time
        z_hist[k] = data.qpos[2]
        q_imu = data.sensordata[imu_quat_adr : imu_quat_adr + 4]
        _, pitch, roll = quat_wxyz_to_euler_zyx(q_imu)
        pitch_hist[k] = pitch
        roll_hist[k] = roll
        ncon_hist[k] = data.ncon

        res = compute_loop_residuals_m(model, data)
        step_max_mm = 0.0
        for lname, val_m in res.items():
            val_mm = val_m * 1000.0
            if val_mm > max_res_per_loop_mm.get(lname, 0.0):
                max_res_per_loop_mm[lname] = val_mm
            if val_mm > step_max_mm:
                step_max_mm = val_mm
        max_res_mm_hist[k] = step_max_mm

    plot_path = results_dir / "physics_sanity_check.png"
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
        axes[0].plot(t_hist, z_hist, label="base_z [m]")
        axes[0].set_ylabel("Base Z [m]")
        axes[0].grid(True, alpha=0.3)
        axes[0].legend(loc="upper right")
        axes[0].set_title("SLR Open-Loop Zero-Torque Physics Sanity Check")

        axes[1].plot(t_hist, pitch_hist, label="pitch [rad]")
        axes[1].plot(t_hist, roll_hist, label="roll [rad]")
        axes[1].set_ylabel("Attitude [rad]")
        axes[1].grid(True, alpha=0.3)
        axes[1].legend(loc="upper right")

        axes[2].plot(t_hist, max_res_mm_hist, color="tab:red", label="max loop residual [mm]")
        axes[2].set_ylabel("Loop Res [mm]")
        axes[2].set_xlabel("Time [s]")
        axes[2].grid(True, alpha=0.3)
        axes[2].legend(loc="upper right")

        fig.tight_layout()
        fig.savefig(plot_path, dpi=140)
        plt.close(fig)
        plot_saved = str(plot_path)
    except Exception as exc:
        plot_saved = f"FAILED: {exc}"

    return {
        "mujoco_py_version": mujoco.__version__,
        "total_mass_kg": float(np.sum(model.body_mass)),
        "nv": int(model.nv),
        "nq": int(model.nq),
        "nu": int(model.nu),
        "timestep_s": dt,
        "duration_s": duration_s,
        "nan_detected": nan_detected,
        "ctrlrange_all_match": ctrlrange_all_match,
        "ctrlrange_audit": ctrlrange_audit,
        "home_loop_residual_mm": {k: round(v * 1000.0, 4) for k, v in home_res.items()},
        "max_loop_residual_mm": {k: round(v, 4) for k, v in max_res_per_loop_mm.items()},
        "max_contacts": int(np.max(ncon_hist)),
        "plot_path": plot_saved,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="SLR MuJoCo headless physical sanity check")
    parser.add_argument("--scene", type=Path, default=SCENE_XML, help="Path to scene.xml")
    parser.add_argument("--duration", type=float, default=1.0, help="Open-loop rollout duration [s]")
    parser.add_argument("--native-only", action="store_true", help="Run only MuJoCo native CLI tools")
    args = parser.parse_args()

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    report: dict = {"scene": str(args.scene)}

    report["native_checks"] = run_native_checks(args.scene, DEFAULT_MUJOCO_DIR)

    if not args.native_only:
        try:
            report["python_mujoco"] = run_python_mujoco_check(args.scene, args.duration, RESULTS_DIR)
        except ModuleNotFoundError:
            report["python_mujoco"] = {
                "available": False,
                "hint": "Install Python mujoco package (e.g. `uv venv slr_sim/.venv && uv pip install --python slr_sim/.venv mujoco numpy matplotlib`) to enable full headless KPI + waveform verification.",
            }

    out_json = RESULTS_DIR / "physics_sanity_check.json"
    out_json.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False))
    print(f"\nReport saved to: {out_json}")

    if not report["native_checks"].get("compile_ok", False):
        return 1
    if isinstance(report.get("python_mujoco"), dict) and report["python_mujoco"].get("nan_detected", False):
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
