#!/usr/bin/env python3
"""Offline analysis of DT ACTIVE control-authority handover continuity.

Read-only: replays logged run08 setpoint transitions and evaluates four
candidate handover policies at the COMMAND layer with a documented
first-order actuator approximation.  It does NOT fly, deploy, or publish.

Evidence levels are explicit:
  MEASURED   - read directly from experiment.bag / CSV
  MODELLED   - computed by the simplified offline model below
  INFERRED   - interpreted from MEASURED+MODELLED; not closed-loop verified
"""
from __future__ import print_function

import argparse
import json
import math
import os

import numpy as np

try:
    import rosbag
    from tf.transformations import euler_from_quaternion
    HAS_ROSBAG = True
except ImportError:
    HAS_ROSBAG = False


SWITCH_ROS_T = 122.172          # run08 measured control-authority switch
DT = 0.02                        # controller/setpoint rate
HORIZON = 8.0                    # evaluation horizon after switch
POLICIES = ("A_direct", "B_rate_limited", "C_state_aligned", "D_state_and_rate")


def measured_transitions(bag_path):
    """Extract per-UAV pre/post switch command vectors from the bag."""
    if not HAS_ROSBAG:
        raise RuntimeError("rosbag/tf unavailable")
    out = {}
    for uav in range(4):
        topic = "/plane_%d/mavros/setpoint_raw/attitude" % uav
        pre = post = None
        with rosbag.Bag(bag_path) as bag:
            for _, msg, stamp in bag.read_messages(topics=[topic]):
                q = msg.orientation
                r, p, y = euler_from_quaternion([q.x, q.y, q.z, q.w])
                vec = (r, p, y, float(msg.thrust))
                if stamp.to_sec() < SWITCH_ROS_T:
                    pre = vec
                else:
                    post = vec
                    break
        out[uav + 1] = {"pre": pre, "post": post}
    return out


def policy_command(pre, post, policy, k, align_tau=0.5, rate_limit=(0.8, 0.8, 0.8, 0.05)):
    """Command vector at step k for each handover policy.

    A: direct step (logged baseline).
    B: bounded rate from pre to post over rate_limit per second.
    C: start from pre, first align to a state-consistent target (=pre),
       then ease to post with exponential tau.
    D: like C but also seeds the controller internal state; command identical
       to C at this layer (distinguished only in controller-state analysis).
    """
    pre = np.asarray(pre, dtype=float)
    post = np.asarray(post, dtype=float)
    t = k * DT
    if policy == "A_direct":
        return post.copy()
    if policy == "B_rate_limited":
        max_delta = np.asarray(rate_limit, dtype=float) * DT
        # Linear bounded-rate ramp from pre to post; clamps at post.
        delta = np.clip(post - pre, -max_delta * (k + 1), max_delta * (k + 1))
        return pre + delta
    # C / D: exponential blend from pre toward post after a short align hold
    alpha = 1.0 - math.exp(-max(t - 0.1, 0.0) / align_tau)
    return pre + alpha * (post - pre)


def simulate_response(pre, post, policy, horizon=HORIZON, tau=0.12):
    """First-order actuator/attitude response to the commanded vector.

    MODELLED approximation: actual = actual + (cmd-actual)*dt/tau. Pitch/yaw
    use the same tau; thrust uses a faster tau/2.  This captures the observed
    ~0.2s roll settling without claiming PX4 inner-loop fidelity.
    """
    n = int(horizon / DT) + 1
    actual = np.asarray(pre, dtype=float).copy()
    cmds = np.zeros((n, 4))
    acts = np.zeros((n, 4))
    for k in range(n):
        cmd = policy_command(pre, post, policy, k)
        cmds[k] = cmd
        taus = np.array([tau, tau, tau, tau / 2.0])
        actual = actual + (cmd - actual) * (DT / taus)
        acts[k] = actual
    return cmds, acts


def measured_lateral(run_dir):
    """MEASURED y-offset from CSV, for grounding the modelled comparison."""
    out = {}
    for uav in range(1, 5):
        a = os.path.join(run_dir, "uav%d_actual.csv" % uav)
        r = os.path.join(run_dir, "uav%d_reference.csv" % uav)
        if not (os.path.isfile(a) and os.path.isfile(r)):
            continue
        da, dr = np.genfromtxt(a, delimiter=",", names=True), np.genfromtxt(r, delimiter=",", names=True)
        out[uav] = {
            "y_offset_at_0_2_5_8s_m": [
                round(float(da["y"][np.argmin(np.abs(da["Time"] - t))] -
                            dr["y"][np.argmin(np.abs(dr["Time"] - t))]), 3)
                for t in (0.0, 2.0, 5.0, 8.0)
            ]
        }
    return out


def metrics(pre, post, cmds, acts):
    """Task-book section C metrics at the command/modelled-response layer."""
    jump = np.abs(np.asarray(post) - np.asarray(pre))
    # transient heading error: modelled yaw tracking error vs post target
    yaw_err = np.abs(acts[:, 2] - post[2])
    # lateral proxy: integrate modelled roll into heading-rate then xy (small-angle)
    g, v = 9.80665, 15.0
    chidot = -g / v * np.tan(np.clip(acts[:, 0], -0.45, 0.45))
    chi = np.cumsum(chidot) * DT
    lateral = np.cumsum(np.sin(chi) * v) * DT
    idx = {s: int(s / DT) for s in (2.0, 5.0, 8.0)}
    return {
        "command_jump_roll_pitch_yaw_thrust": [round(float(x), 4) for x in jump],
        "max_modelled_heading_error_rad": round(float(np.max(yaw_err)), 4),
        "max_modelled_lateral_offset_m": round(float(np.max(np.abs(lateral))), 4),
        "lateral_offset_at_2_5_8s_m": [round(float(lateral[idx[s]]), 4) for s in (2.0, 5.0, 8.0)],
        "command_saturation_fraction": round(float(np.mean(np.abs(cmds[:, 0]) >= 0.449)), 4),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--run-dir", required=True, help="run directory with uav*_actual.csv")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    trans = measured_transitions(args.bag)
    meas = measured_lateral(args.run_dir)
    report = {"evidence": {"transitions": "MEASURED", "responses": "MODELLED",
                           "measured_lateral": "MEASURED"},
              "per_uav": {}, "measured_lateral": meas}
    for uav, tp in sorted(trans.items()):
        row = {"pre": [round(float(x), 4) for x in tp["pre"]],
               "post": [round(float(x), 4) for x in tp["post"]],
               "policies": {}}
        for pol in POLICIES:
            cmds, acts = simulate_response(tp["pre"], tp["post"], pol)
            row["policies"][pol] = metrics(tp["pre"], tp["post"], cmds, acts)
        report["per_uav"][str(uav)] = row
    with open(args.out, "w") as f:
        json.dump(report, f, indent=2)
    print("wrote", args.out)


if __name__ == "__main__":
    main()
