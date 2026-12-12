#!/usr/bin/env python3
"""
Stage E: sensitivity of the attitude-corrected marker offset to the calibration choices,
and design-rule checks for the tracking losses.

For flights A and B it recomputes the headline numbers under perturbations of
  - the image-time offset (lag),
  - camera mounting yaw (rotation about the optical axis / body z),
  - camera mounting tilt (small rotation about body x and y: a camera not pointing exactly down),
and estimates pose noise from the detection-to-detection scatter of the static marker.

Headline numbers:
  A_641_658_mean   mean corrected offset in flight A, OFFBOARD detections 641-658 s on the bag clock (hold at 3.7 m)
  A_off_frac015    share of flight A OFFBOARD detections with corrected offset < 0.15 m
  B_off_mean       mean corrected offset, flight B OFFBOARD
  B_off_frac015    share of flight B OFFBOARD detections with corrected offset < 0.15 m

Usage: python3 sensitivity_analysis.py --bags bags --out stage_a_outputs
"""
import argparse, json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mcap_ros2_reader import read_mcap
from bag_analysis import R_CODE, CAM_OFFSET, Rz, Rq, NAV

FLIGHTS = {"A": ("rosbag2_2026_08_26-18_49_01_0.mcap", 0.9), "B": ("rosbag2_2026_08_26-19_06_45_0.mcap", 1.0)}
VFOV_HALF = np.radians(28.83 / 2)
MARKER = 0.5


def Rx(d):
    c, s = np.cos(np.radians(d)), np.sin(np.radians(d))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(d):
    c, s = np.cos(np.radians(d)), np.sin(np.radians(d))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def load(path):
    msgs, _, _ = read_mcap(path, topics={"/aruco/pose", "/fmu/out/vehicle_attitude",
                                         "/fmu/out/vehicle_local_position_v1", "/fmu/out/vehicle_status_v1"})
    t0 = min(t for v in msgs.values() for t, _ in v) * 1e-9
    ap = msgs["/aruco/pose"]
    D = {"t0": t0,
         "ta": np.array([m["header"]["stamp"]["sec"] + m["header"]["stamp"]["nanosec"] * 1e-9 for _, m in ap]),
         "trc": np.array([t * 1e-9 for t, _ in ap]) - t0,
         "P": np.array([[m["pose"]["position"][k] for k in "xyz"] for _, m in ap]),
         "tq": np.array([m["timestamp_sample"] * 1e-6 for _, m in msgs["/fmu/out/vehicle_attitude"]]),
         "Q": np.array([m["q"] for _, m in msgs["/fmu/out/vehicle_attitude"]]),
         "tl": np.array([m["timestamp_sample"] * 1e-6 for _, m in msgs["/fmu/out/vehicle_local_position_v1"]]),
         "X": np.array([[m["x"], m["y"], m["z"]] for _, m in msgs["/fmu/out/vehicle_local_position_v1"]]),
         "ts": np.array([m["timestamp"] * 1e-6 for _, m in msgs["/fmu/out/vehicle_status_v1"]]),
         "nav": np.array([m["nav_state"] for _, m in msgs["/fmu/out/vehicle_status_v1"]])}
    return D


def corrected(D, lag, yaw=0.0, tilt_x=0.0, tilt_y=0.0):
    t = D["ta"] + lag
    q = np.stack([np.interp(t, D["tq"], D["Q"][:, k]) for k in range(4)], -1)
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    M = Rx(tilt_x) @ Ry(tilt_y) @ Rz(yaw) @ R_CODE
    pn = np.einsum("nij,nj->ni", Rq(q), (M @ D["P"].T).T + CAM_OFFSET)
    V = np.stack([np.interp(t, D["tl"], D["X"][:, k]) for k in range(3)], -1)
    k = np.clip(np.searchsorted(D["ts"], t) - 1, 0, len(D["ts"]) - 1)
    mode = np.array([NAV.get(n, str(n)) for n in D["nav"][k]])
    return np.hypot(pn[:, 0], pn[:, 1]), V + pn, mode, t - D["t0"]


def headline(DA, DB, dlag=0.0, **kw):
    cA, _, mA, tA = corrected(DA, FLIGHTS["A"][1] + dlag, **kw)
    cB, _, mB, tB = corrected(DB, FLIGHTS["B"][1] + dlag, **kw)
    oA, oB = mA == "OFFBOARD", mB == "OFFBOARD"
    w = (tA >= 641) & (tA <= 658) & oA
    return {"A_641_658_mean": float(cA[w].mean()), "A_641_658_frac015": float((cA[w] < 0.15).mean()),
            "A_off_frac015": float((cA[oA] < 0.15).mean()),
            "B_off_mean": float(cB[oB].mean()), "B_off_frac015": float((cB[oB] < 0.15).mean())}


def pose_noise(D, lag):
    """Detection-to-detection jitter of the estimated static marker position (m), consecutive detections < 0.05 s apart."""
    _, MW, _, t = corrected(D, lag)
    d = np.diff(MW[:, :2], axis=0)
    dt = np.diff(t)
    ok = dt < 0.05
    return float(np.sqrt(np.mean(np.sum(d[ok] ** 2, axis=1)) / 2))   # per-detection SD (diff of two -> /sqrt2)


def design_rule(path_results):
    """For each close-range loss: required height for the full marker to stay in view, using the camera-frame offset."""
    r = json.load(open(path_results))
    return r


def loss_rule(D, results_json):
    """Tracking-loss events with the marker-in-view rule (computed in bag_analysis.py from the true marker outline)."""
    ev = json.load(open(results_json))["tracking_loss_events"]
    keys = ("t_s", "range_m", "camera_offset_m", "marker_rotation_deg", "min_edge_margin_px_last_0p5s",
            "min_edge_margin_m_last_0p5s", "h_min_actual_rotation_m", "h_min_any_rotation_m", "mode")
    return [{k: (round(e[k], 2) if isinstance(e[k], float) else e[k]) for k in keys} for e in ev]


MOUNTS = {f"rot{d}": d for d in (0, 90, 180, 270)}


def holdout(D, segs, win=None):
    """Fit mounting and image-time offset on one self-calibration segment only and evaluate on the other.
    segs are in bag receive time. Returns, per fit segment, the chosen calibration, the scatter on the held-out
    segment, and the headline numbers under that calibration."""
    lags = np.round(np.arange(-0.3, 1.31, 0.05), 2)
    mounts = {f"rot{d}": Rz(d) @ R_CODE for d in (0, 90, 180, 270)}
    mounts.update({f"mirror_rot{d}": Rz(d) @ R_CODE @ np.diag([1, -1, 1]) for d in (0, 90, 180, 270)})

    def solve(M, lag):
        t = D["ta"] + lag
        q = np.stack([np.interp(t, D["tq"], D["Q"][:, k]) for k in range(4)], -1)
        q /= np.linalg.norm(q, axis=1, keepdims=True)
        pn = np.einsum("nij,nj->ni", Rq(q), (M @ D["P"].T).T + CAM_OFFSET)
        V = np.stack([np.interp(t, D["tl"], D["X"][:, k]) for k in range(3)], -1)
        k = np.clip(np.searchsorted(D["ts"], t) - 1, 0, len(D["ts"]) - 1)
        return np.hypot(pn[:, 0], pn[:, 1]), V + pn, D["nav"][k] == 14, t - D["t0"]

    def scat(MW, a, b):
        s = (D["trc"] >= a) & (D["trc"] <= b)
        return float(np.sqrt(MW[s, 0].var() + MW[s, 1].var()))

    out = []
    for i, (a, b) in enumerate(segs):
        other = segs[1 - i]
        best = min((scat(solve(M, l)[1], a, b), n, float(l)) for n, M in mounts.items() for l in lags)
        cor, MW, off, t = solve(mounts[best[1]], best[2])
        r = {"fit_segment_s": [a, b], "mount": best[1], "lag_s": best[2], "fit_scatter_m": best[0],
             "heldout_segment_s": list(other), "heldout_scatter_m": scat(MW, *other),
             "offboard_frac_within_0p15m": float((cor[off] < 0.15).mean()), "offboard_mean_m": float(cor[off].mean())}
        if win:
            w = (t >= win[0]) & (t <= win[1]) & off
            r.update({"window_s": list(win), "window_n": int(w.sum()), "window_mean_m": float(cor[w].mean()),
                      "window_frac_within_0p15m": float((cor[w] < 0.15).mean())})
        out.append(r)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--bags", default="bags")
    ap.add_argument("--out", default="stage_a_outputs")
    a = ap.parse_args()
    DA = load(os.path.join(a.bags, FLIGHTS["A"][0]))
    DB = load(os.path.join(a.bags, FLIGHTS["B"][0]))
    res = {"baseline": headline(DA, DB)}
    for dl in (-0.2, -0.1, 0.1, 0.2):
        res[f"lag{dl:+.1f}s"] = headline(DA, DB, dlag=dl)
    for yw in (-2, 2):
        res[f"yaw{yw:+d}deg"] = headline(DA, DB, yaw=yw)
    for tx in (-2, -1, 1, 2):
        res[f"tilt_x{tx:+d}deg"] = headline(DA, DB, tilt_x=tx)
        res[f"tilt_y{tx:+d}deg"] = headline(DA, DB, tilt_y=tx)
    res["pose_noise_sd_m"] = {"A": pose_noise(DA, FLIGHTS["A"][1]), "B": pose_noise(DB, FLIGHTS["B"][1])}
    res["loss_rule"] = {"A": loss_rule(DA, os.path.join(a.out, "bag1849_results.json")),
                        "B": loss_rule(DB, os.path.join(a.out, "bag1906_results.json"))}
    res["calibration_holdout"] = {"A": holdout(DA, [(360.0, 384.0), (642.0, 669.5)], (641, 658)),
                                  "B": holdout(DB, [(186.2, 235.85), (146.85, 163.9)])}
    json.dump(res, open(os.path.join(a.out, "sensitivity_results.json"), "w"), indent=1)
    keys = list(res["baseline"].keys())
    print("case".ljust(14), *[k.ljust(18) for k in keys])
    for c, v in res.items():
        if isinstance(v, dict) and "A_641_658_mean" in v:
            print(c.ljust(14), *[f"{v[k]:.3f}".ljust(18) for k in keys])
    print("pose noise", res["pose_noise_sd_m"])
    for f in ("A", "B"):
        for e in res["loss_rule"][f]:
            print(f, e)
        for h in res["calibration_holdout"][f]:
            print(f, "holdout", h)
