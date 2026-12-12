#!/usr/bin/env python3
"""
Stage A log analysis for the FYDP "Rapid-Response Autonomous Emergency Supply
Delivery System" -> Drones (MDPI) manuscript.

Reproduces every number quoted in the Stage A audit from the CSV logs supplied
by the authors. No values are hard-coded except the analysis windows, which are
documented below and printed with the results.

Usage:
    python3 stage_a_log_analysis.py --data <folder with CSVs> --out <output folder>

Input files (exact names as supplied):
    Real_Flight_aruco_pose_full 1.csv        t_sec, x_m, y_m, z_m, horiz_err_m
    Real_Flight_aruco_descent_window 1.csv   same columns, 17 s excerpt
    Real_Flight_altitude_full 1.csv          t_sec, altitude_m (up positive)
    Simulated_Flight_land_art_multirotor.csv  PX4 SITL, ROS 2 topics exported (PlotJuggler-style)
    Simulated_Flight_noise_land_art.csv
    Simulated_Flight_hold_0ms_multirotor.csv
    Simulated_Flight_takeoff_15ms_multirotor.csv
    Simulated_Flight_vtol_land_art.csv
    Simulated_Flight_vtol_hold_0ms.csv
    Simulated_Flight_vtol_takeoff_15ms.csv

IMPORTANT ASSUMPTIONS (must be confirmed by the authors, see audit):
  A1. Real-flight x_m, y_m, z_m are the ArUco translation vector (tvec) in the
      camera optical frame; horiz_err_m = hypot(x_m, y_m) (verified numerically
      below). It is NOT attitude-compensated and NOT a ground-frame landing error.
  A2. Real-flight CSVs share one time base (verified: corr(z_m, altitude) > 0.9).
  A3. Simulation: the ArUco marker is at the PX4 local-frame origin. This is
      UNVERIFIED; it requires the marker pose in aruco.sdf and the vehicle spawn pose.
"""
import argparse
import json
import os

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

P = "/fmu/out/vehicle_local_position/"
GAP_S = 0.5            # a pause in detections longer than this splits a tracking segment
FINAL_START = 641.0    # start of report's "descent window" (t of first row of that file in full log)
FINAL_END = 668.49     # last marker detection in the log


def summ(v):
    v = np.asarray(v, float)
    v = v[~np.isnan(v)]
    return {"n": int(v.size), "mean": float(v.mean()), "sd": float(v.std(ddof=1)),
            "median": float(np.median(v)), "p95": float(np.percentile(v, 95)),
            "min": float(v.min()), "max": float(v.max()),
            "rms": float(np.sqrt(np.mean(v ** 2)))}


def report_style(v):
    """Statistics exactly as the FYDP report computed them (population SD, raw RMS)."""
    v = np.asarray(v, float)
    v = v[~np.isnan(v)]
    return {"RMS": float(np.sqrt(np.mean(v ** 2))), "Mean": float(v.mean()),
            "SD": float(v.std(ddof=0)), "Min": float(v.min()), "Max": float(v.max()), "n": int(v.size)}


def real_flight(data, out):
    pose = pd.read_csv(os.path.join(data, "Real_Flight_aruco_pose_full 1.csv"))
    alt = pd.read_csv(os.path.join(data, "Real_Flight_altitude_full 1.csv"))
    win = pd.read_csv(os.path.join(data, "Real_Flight_aruco_descent_window 1.csv"))
    res = {}

    # --- integrity checks
    res["horiz_err_equals_hypot_xy_maxdiff_m"] = float(np.abs(np.hypot(pose.x_m, pose.y_m) - pose.horiz_err_m).max())
    alt_at_pose = np.interp(pose.t_sec, alt.t_sec, alt.altitude_m)
    res["corr_camera_z_vs_altitude"] = float(np.corrcoef(pose.z_m, alt_at_pose)[0, 1])
    res["session_duration_s"] = float(alt.t_sec.iloc[-1] - alt.t_sec.iloc[0])
    res["altitude_rate_hz"] = float(1 / np.median(np.diff(alt.t_sec)))
    res["pose_median_rate_hz"] = float(1 / np.median(np.diff(pose.t_sec)))

    # locate descent-window excerpt in full log
    m = np.where((np.abs(pose.x_m - win.x_m[0]) < 1e-4) & (np.abs(pose.y_m - win.y_m[0]) < 1e-4)
                 & (np.abs(pose.z_m - win.z_m[0]) < 1e-4))[0]
    res["descent_window_start_in_full_log_s"] = float(pose.t_sec.iloc[m[0]])
    res["descent_window_duration_s"] = float(win.t_sec.iloc[-1])

    # --- tracking segments
    t = pose.t_sec.values
    dt = np.diff(t)
    br = np.where(dt > GAP_S)[0]
    starts, ends = np.r_[0, br + 1], np.r_[br, len(pose) - 1]
    segs = []
    for s, e in zip(starts, ends):
        g = pose.iloc[s:e + 1]
        segs.append({"t_start": float(t[s]), "t_end": float(t[e]), "duration_s": float(t[e] - t[s]),
                     "n_detections": int(e - s + 1), "cam_range_z_min_m": float(g.z_m.min()),
                     "cam_range_z_max_m": float(g.z_m.max()),
                     "offset_mean_m": float(g.horiz_err_m.mean()), "offset_max_m": float(g.horiz_err_m.max()),
                     "altitude_est_mean_m": float(np.interp(g.t_sec, alt.t_sec, alt.altitude_m).mean())})
    seg_df = pd.DataFrame(segs)
    seg_df.to_csv(os.path.join(out, "real_tracking_segments.csv"), index=False)
    res["n_tracking_segments"] = len(segs)
    res["tracked_time_total_s"] = float(seg_df.duration_s.sum())
    res["gaps_over_0p5s"] = [(round(float(t[i]), 2), round(float(dt[i]), 2)) for i in br]

    # --- final approach (last tracking period before marker lost)
    fa = pose[(pose.t_sec >= FINAL_START) & (pose.t_sec <= FINAL_END)]
    fdt = np.diff(fa.t_sec.values)
    res["final_approach"] = {
        "t_start": float(fa.t_sec.iloc[0]), "t_end": float(fa.t_sec.iloc[-1]),
        "duration_s": float(fa.t_sec.iloc[-1] - fa.t_sec.iloc[0]),
        "n_detections": int(len(fa)),
        "detections_per_s": float(len(fa) / (fa.t_sec.iloc[-1] - fa.t_sec.iloc[0])),
        "time_coverage_frac_gap_le_0p1s": float(fdt[fdt <= 0.1].sum() / (fa.t_sec.iloc[-1] - fa.t_sec.iloc[0])),
        "n_gaps_gt_0p2s": int((fdt > 0.2).sum()), "longest_gap_s": float(fdt.max()),
        "cam_range_start_m": float(fa.z_m.iloc[:10].mean()), "cam_range_end_m": float(fa.z_m.iloc[-10:].mean()),
        "mean_descent_rate_mps": float((fa.z_m.iloc[:10].mean() - fa.z_m.iloc[-10:].mean())
                                       / (fa.t_sec.iloc[-1] - fa.t_sec.iloc[0])),
        "offset": summ(fa.horiz_err_m), "x_bias": summ(fa.x_m), "y_bias": summ(fa.y_m),
        "offset_last_1s": summ(fa[fa.t_sec >= fa.t_sec.iloc[-1] - 1].horiz_err_m),
        "altitude_estimate_at_start_m": float(np.interp(fa.t_sec.iloc[0], alt.t_sec, alt.altitude_m)),
        "altitude_estimate_at_end_m": float(np.interp(fa.t_sec.iloc[-1], alt.t_sec, alt.altitude_m)),
    }
    res["report_descent_window_offset"] = summ(win.horiz_err_m)
    res["report_descent_window_cam_range"] = summ(win.z_m)

    # --- altitude estimate vs camera range: offset between the two references over time
    off = pose.z_m.values - alt_at_pose
    res["cam_range_minus_altitude"] = {f"{a:.0f}-{b:.0f}s": float(np.median(off[(t >= a) & (t <= b)]))
                                       for a, b in [(316, 318), (334, 339), (359, 383), (515, 519), (641, 669)]}

    # altitude estimate features
    a = alt.altitude_m.values
    ta = alt.t_sec.values
    pre = (ta < 305)
    res["altitude_pre_takeoff_range_m"] = [float(a[pre].min()), float(a[pre].max())]
    da = np.diff(a) / np.diff(ta)
    k = np.argmin(da)
    res["largest_altitude_drop"] = {"t_s": float(ta[k]), "rate_mps": float(da[k]),
                                    "alt_495_to_510": [float(np.interp(495, ta, a)), float(np.interp(507, ta, a)),
                                                       float(np.interp(510, ta, a))]}
    res["altitude_min_after_668_m"] = float(a[ta > 668].min())
    res["altitude_min_after_668_t_s"] = float(ta[ta > 668][np.argmin(a[ta > 668])])

    # --- figures
    fig, ax = plt.subplots(figsize=(8, 3.2))
    ax.plot(alt.t_sec, alt.altitude_m, lw=1, color="#4a4a4a", label="Altitude estimate (log), up +")
    ax.scatter(pose.t_sec, pose.z_m, s=2, color="#c0392b", label="Camera-to-marker range z (ArUco)")
    for _, sgm in seg_df.iterrows():
        ax.axvspan(sgm.t_start, sgm.t_end + 0.05, color="#c0392b", alpha=0.08, lw=0)
    ax.set_xlabel("Time since log start (s)")
    ax.set_ylabel("m")
    ax.legend(loc="lower left", fontsize=8, frameon=False)
    ax.set_title("Real flight: altitude estimate vs. marker range (shaded = marker tracked)", fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "fig_real_altitude_vs_marker_range.png"), dpi=300)
    plt.close(fig)

    fig, ax = plt.subplots(2, 1, figsize=(8, 4.6), sharex=True)
    ax[0].plot(fa.t_sec, fa.horiz_err_m, lw=1, color="#1f4e79", label="|(x, y)|")
    ax[0].plot(fa.t_sec, fa.x_m, lw=0.8, color="#7f8c8d", label="x (camera frame)")
    ax[0].plot(fa.t_sec, fa.y_m, lw=0.8, color="#b9770e", label="y (camera frame)")
    ax[0].axhline(0, color="k", lw=0.5)
    ax[0].axvline(win.t_sec.iloc[-1] + FINAL_START, ls="--", lw=0.8, color="k")
    ax[0].text(win.t_sec.iloc[-1] + FINAL_START + 0.2, 0.5, "end of report's\n17 s window", fontsize=7)
    ax[0].set_ylabel("Offset (m)")
    ax[0].legend(fontsize=7, ncol=3, frameon=False, loc="upper left")
    ax[1].plot(fa.t_sec, fa.z_m, lw=0.8, color="#c0392b")
    ax[1].set_ylabel("Range z (m)")
    ax[1].set_xlabel("Time since log start (s); tracking lost after last sample")
    fig.suptitle("Real flight: final marker-tracking period (uncompensated camera-frame offset)", fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "fig_real_final_approach.png"), dpi=300)
    plt.close(fig)
    return res


SIM = {
    "MR_land_clean": "Simulated_Flight_land_art_multirotor.csv",
    "MR_land_noise": "Simulated_Flight_noise_land_art.csv",
    "MR_hover_0ms": "Simulated_Flight_hold_0ms_multirotor.csv",
    "MR_takeoff_15ms": "Simulated_Flight_takeoff_15ms_multirotor.csv",
    "VTOL_land_clean": "Simulated_Flight_vtol_land_art.csv",
    "VTOL_hover_0ms": "Simulated_Flight_vtol_hold_0ms.csv",
    "VTOL_takeoff_15ms": "Simulated_Flight_vtol_takeoff_15ms.csv",
}


def simulation(data, out):
    res, rows = {}, []
    for key, fn in SIM.items():
        d = pd.read_csv(os.path.join(data, fn))
        r = {"file": fn, "duration_s": float(d["__time"].max() - d["__time"].min())}
        for c, lab in [("roll_deg", "roll_deg"), ("pitch_deg", "pitch_deg"), (P + "ax", "ax"),
                       (P + "ay", "ay"), (P + "dist_bottom", "dist_bottom")]:
            r[lab] = report_style(d[c])
            rows.append({"run": key, "signal": lab, **r[lab]})
        L = d[["__time", P + "x", P + "y", P + "z", P + "vz", P + "dist_bottom"]].dropna()
        tt = L["__time"].values - L["__time"].values[0]
        x, y, z, vz, db = (L[P + "x"].values, L[P + "y"].values, L[P + "z"].values,
                           L[P + "vz"].values, L[P + "dist_bottom"].values)
        r["dist_bottom_valid_frac"] = float(d[P + "dist_bottom_valid"].mean())
        if "land" in key:
            i = np.where(db < 0.25)[0][0]
            i0 = np.where(vz > 0.2)[0][0]
            r["start_xy"] = [float(x[0]), float(y[0])]
            r["touchdown_t_s"] = float(tt[i])
            r["touchdown_xy_m"] = [float(x[i]), float(y[i])]
            r["touchdown_dist_from_local_origin_m"] = float(np.hypot(x[i], y[i]))
            r["mean_descent_rate_mps"] = float(vz[i0:i].mean())
        else:
            zf = z[-1]
            k = np.where(np.abs(z) > 0.9 * abs(zf))[0][0]
            rdev = np.hypot(x - x[0], y - y[0])
            r["max_horiz_dev_from_start_m"] = float(rdev.max())
            r["max_horiz_dev_after_reaching_alt_m"] = float(rdev[k:].max())
            r["final_z_m"] = float(zf)
        res[key] = r
    pd.DataFrame(rows).to_csv(os.path.join(out, "sim_recomputed_report_metrics.csv"), index=False)
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=".")
    ap.add_argument("--out", default="stage_a_outputs")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    results = {"real_flight": real_flight(a.data, a.out), "simulation": simulation(a.data, a.out),
               "parameters": {"GAP_S": GAP_S, "FINAL_START": FINAL_START, "FINAL_END": FINAL_END}}
    with open(os.path.join(a.out, "stage_a_results.json"), "w") as f:
        json.dump(results, f, indent=2)
    print(json.dumps(results, indent=2))
