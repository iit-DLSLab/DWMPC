"""Headless DWMPC demo: Aliengo trotting in gym-quadruped (MuJoCo), no viewer.

Same control loop as example/sim_dwmpc.py (MPC at 100 Hz, simulation at 200 Hz,
PD tracking of the MPC joint references), but with a fixed forward velocity
command instead of keyboard input, a finite duration, and no rendering.

Environment variables:
    DWMPC_DEMO_SECONDS  simulated time in seconds (default 10)
    DWMPC_REF_VEL       forward velocity command in m/s (default 0.3)
    DWMPC_OUT_DIR       directory for the CSV trajectory log (default: a new temp dir)

Prints `[demo] RESULT: PASS` if the robot never falls (no base/thigh contact
with the ground), keeps its base above 0.2 m and walks forward at least 40 %
of the commanded distance; otherwise `[demo] RESULT: FAIL`.
"""
import csv
import os
import sys
import tempfile
import time

import numpy as np
import pydwmpc
from gym_quadruped.quadruped_env import QuadrupedEnv


def main() -> int:
    duration = float(os.environ.get("DWMPC_DEMO_SECONDS", "10"))
    ref_vel = float(os.environ.get("DWMPC_REF_VEL", "0.3"))
    out_dir = os.environ.get("DWMPC_OUT_DIR") or tempfile.mkdtemp(prefix="dwmpc_demo_")
    os.makedirs(out_dir, exist_ok=True)

    mpc_frequency = 100.0
    sim_frequency = 200.0
    env = QuadrupedEnv(
        robot="aliengo",
        scene="flat",
        sim_dt=1 / sim_frequency,
        ref_base_lin_vel=ref_vel,
        ground_friction_coeff=1.5,
        base_vel_command_type="forward",
        state_obs_names=tuple(QuadrupedEnv.ALL_OBS),
    )
    env.reset(random=False)

    mpc = pydwmpc.Dwmpc()
    mpc.init()
    mpc.startWalking()
    tau = pydwmpc.DoubleVector([0.0] * 12)
    des_q = pydwmpc.DoubleVector([0.0] * 12)
    des_dq = pydwmpc.DoubleVector([0.0] * 12)
    contact = pydwmpc.DoubleVector([0.0] * 4)
    kp, kd = 20, 3
    mpc.setStepHeight(0.1)

    n_steps = int(round(duration * sim_frequency))
    ratio = int(sim_frequency / mpc_frequency)
    solve_ms = []
    min_height = np.inf
    fell = False
    nan_seen = False
    p0 = env.mjData.qpos[:3].copy()
    rows = []

    for timer in range(n_steps):
        qpos = env.mjData.qpos
        qvel = env.mjData.qvel
        if timer % ratio == 0:
            feet = env.feet_pos("world")
            foot_op = np.array([feet.FL, feet.FR, feet.RL, feet.RR], order="F")
            cs = env.feet_contact_state()[0]
            contact_op = np.array([float(cs.FL), float(cs.FR), float(cs.RL), float(cs.RR)])
            quat = np.array([qpos[4], qpos[5], qpos[6], qpos[3]])  # x, y, z, w
            ref_lin, ref_ang = env.target_base_vel()
            omega = env.base_configuration[:3, :3] @ qvel[3:6]
            t0 = time.perf_counter()
            mpc.run(qpos[:3].copy(), quat, qpos[7:].copy(), qvel[:3].copy(), omega,
                    qvel[6:].copy(), 1 / mpc_frequency, contact_op, foot_op,
                    env.heading_orientation_SO3.transpose() @ ref_lin, ref_ang,
                    np.array([0.0, 0.0, 0.0, 1.0]), contact, tau, des_q, des_dq)
            solve_ms.append((time.perf_counter() - t0) * 1e3)
            mpc.prepare()
        action_torque = (np.array(tau.getList())
                         + kp * (np.array(des_q.getList()) - qpos[7:])
                         + kd * (np.array(des_dq.getList()) - qvel[6:]))
        if not np.all(np.isfinite(action_torque)):
            nan_seen = True
            break
        action = np.zeros(env.mjModel.nu)
        action[env.legs_tau_idx.FL] = action_torque[:3]
        action[env.legs_tau_idx.FR] = action_torque[3:6]
        action[env.legs_tau_idx.RL] = action_torque[6:9]
        action[env.legs_tau_idx.RR] = action_torque[9:]
        _, _, is_terminated, _, _ = env.step(action=action)
        base = env.mjData.qpos[:3]
        min_height = min(min_height, float(base[2]))
        if timer % 20 == 0:
            rows.append([timer / sim_frequency, *base.tolist(), *env.mjData.qvel[:3].tolist()])
        if is_terminated:
            fell = True
            print(f"[demo] environment terminated (invalid contact) at t={timer / sim_frequency:.2f} s")
            break

    sim_time = (timer + 1) / sim_frequency
    p1 = env.mjData.qpos[:3].copy()
    dist = float(p1[0] - p0[0])
    env.close()

    csv_path = os.path.join(out_dir, "dwmpc_trajectory.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["t", "x", "y", "z", "vx", "vy", "vz"])
        writer.writerows(rows)

    s = np.array(solve_ms)
    print(f"[demo] simulated {sim_time:.2f} s, {len(s)} MPC calls (2 subsystems: front/back legs)")
    print(f"[demo] MPC run() wall time [ms]: mean {s.mean():.2f}, median {np.median(s):.2f}, "
          f"p95 {np.percentile(s, 95):.2f}, max {s.max():.2f}")
    print(f"[demo] forward distance {dist:.3f} m (commanded {ref_vel * duration:.3f} m), "
          f"mean vx {dist / sim_time:.3f} m/s, lateral drift {float(p1[1] - p0[1]):.3f} m")
    print(f"[demo] base height: min {min_height:.3f} m, final {float(p1[2]):.3f} m")
    print(f"[demo] trajectory log: {csv_path}")

    ok = (not fell and not nan_seen and sim_time >= duration - 1e-6
          and min_height > 0.2 and dist > 0.4 * ref_vel * duration)
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
