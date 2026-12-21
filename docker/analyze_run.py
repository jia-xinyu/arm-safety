#!/usr/bin/env python3
"""Evaluate one Gazebo run of arm-safety from the authors' CSV log (log/data/sim_data.csv).

Column layout follows commonBridge::logCommandData() (and log/plot_distance.py):
  0 time | 1-7 q_des | 8-14 q_data | ... | 69 dist_idx | 70 dist_min | 71 dist_relax |
  72-81 distances of the collision pairs | 82-84 reference EE position | ... | 107 MPC solve time.
Checks (paper Sec. V-A, Fig. 4): every logged link-obstacle distance stays above d_th1 (0.02 m) and the
end-effector reaches the target FK(q_1) within --ee-tol. Prints "[demo] RESULT: PASS|FAIL".
"""
import argparse
import math
import sys

import numpy as np
import pinocchio as pin
import yaml

COL_Q = slice(8, 15)
COL_DMIN = 70
COL_DIST = slice(72, 82)
COL_PREF = slice(82, 85)
COL_TSOLVE = 107


def load_rows(path):
    rows = []
    with open(path) as fh:
        for line in fh:
            parts = line.rstrip("\n").split("\t")
            if len(parts) < COL_TSOLVE + 1:
                continue
            try:
                rows.append([float(x) for x in parts[:COL_TSOLVE + 1]])
            except ValueError:
                continue
    return np.array(rows)


def tip_model(urdf):
    """Same reduced model and 'tip' frame as src/common/robotModel.cpp."""
    full = pin.buildModelFromUrdf(urdf)
    locked = [full.getJointId("panda_finger_joint1"), full.getJointId("panda_finger_joint2")]
    model = pin.buildReducedModel(full, locked, np.zeros(full.nq))
    placement = pin.SE3(np.eye(3), np.array([0.0, 0.0, 0.1070 + 0.1034]))
    model.addFrame(pin.Frame("tip", 7, 26, placement, pin.FrameType.OP_FRAME))
    return model, model.createData(), model.getFrameId("tip")


def ee_pos(model, data, fid, q):
    pin.framesForwardKinematics(model, data, np.asarray(q, dtype=float))
    return data.oMf[fid].translation.copy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("traj_yaml")
    ap.add_argument("--urdf", required=True)
    ap.add_argument("--d-th", type=float, default=0.02)
    ap.add_argument("--ee-tol", type=float, default=0.03)
    a = ap.parse_args()

    with open(a.traj_yaml) as fh:
        cfg = yaml.safe_load(fh)
    rows = load_rows(a.csv)
    if rows.size == 0:
        print("[demo] no log rows in", a.csv)
        print("[demo] RESULT: FAIL (empty log)")
        return 1

    tsolve = rows[:, COL_TSOLVE]
    active = rows[tsolve > 0]          # rows after the first MPC solution
    dist = active[:, COL_DIST]
    pairs = dist[:, np.any(dist != 0, axis=0)]
    model, data, fid = tip_model(a.urdf)

    # Final target: FK of the last q_k in the experiment file.
    keys = sorted(k for k in cfg if k.startswith("q_") and k[2:].isdigit())
    q_goal = np.radians(cfg[keys[-1]])
    p_goal = ee_pos(model, data, fid, q_goal)
    p_final = ee_pos(model, data, fid, rows[-1, COL_Q])
    ee_err = float(np.linalg.norm(p_final - p_goal))
    ee_track = np.array([np.linalg.norm(ee_pos(model, data, fid, r[COL_Q]) - r[COL_PREF])
                         for r in active[::50]])

    t_unique = np.unique(tsolve[tsolve > 0])
    print(f"[demo] log rows: {len(rows)} ({rows[-1, 0]:.2f} s at 1 kHz log), with MPC active: {len(active)}")
    print(f"[demo] collision pairs logged: {pairs.shape[1]}")
    if pairs.size:
        dmin = float(pairs.min())
        imin = int(np.argmin(pairs.min(axis=1)))
        print(f"[demo] min link-obstacle distance: {dmin:.4f} m at t = {active[imin, 0]:.2f} s "
              f"(threshold d_th1 = {a.d_th} m); per pair min: "
              + ", ".join(f"{x:.3f}" for x in pairs.min(axis=0)))
    else:
        dmin = -math.inf
        print("[demo] no obstacle distances logged (obstacle not in the MPC): the distance check cannot pass")
    print(f"[demo] MPC solve time: mean {1e3 * t_unique.mean():.1f} ms, median {1e3 * np.median(t_unique):.1f} ms, "
          f"max {1e3 * t_unique.max():.1f} ms over {len(t_unique)} distinct solves (MPC period 50 ms)")
    print(f"[demo] EE vs straight-line reference: mean {ee_track.mean():.3f} m, max {ee_track.max():.3f} m")
    print(f"[demo] EE target {np.round(p_goal, 3).tolist()}, final {np.round(p_final, 3).tolist()}, "
          f"error {ee_err:.4f} m (tolerance {a.ee_tol} m)")

    ok_dist = dmin > a.d_th
    ok_ee = ee_err < a.ee_tol
    verdict = "PASS" if (ok_dist and ok_ee) else "FAIL"
    print(f"[demo] RESULT: {verdict} (min distance {dmin:.4f} m {'>' if ok_dist else '<='} {a.d_th} m; "
          f"final EE error {ee_err:.4f} m {'<' if ok_ee else '>='} {a.ee_tol} m)")
    return 0 if verdict == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
