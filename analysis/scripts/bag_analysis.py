#!/usr/bin/env python3
"""
Stage A: analysis of ROS 2 bag rosbag2_2026_08_26-18_49_01 (the session behind the CSV files).

Reads the MCAP directly (mcap_ros2_reader.py, no ROS needed) and computes:
  - flight phases (arming, nav_state) from /fmu/out/vehicle_status_v1
  - raw camera-frame marker offset |(tvec_x, tvec_y)|  (what the report plotted)
  - attitude-corrected horizontal offset between vehicle and marker in the local NED frame,
    using the same geometry as aruco_landing.py (camera optical->body rotation, 0.1 m offset)
  - camera mounting and image-timestamp offset chosen by minimising the scatter of the
    estimated (static) marker position (self-calibration)
  - ground-level estimate in the EKF frame over time (in-flight height-reference drift)
  - touchdown position relative to the estimated marker position (manual landing)

Time convention: all times are seconds on the companion computer's clock, measured from the
first message in the bag. Detection times are the image stamp plus the calibrated image-time
offset (the estimated capture time), so they share one clock with the PX4 messages and the
flight modes. Self-calibration segments (--segments) are given in bag receive time.
Usage: python3 bag_analysis.py --bag <file.mcap> --out stage_a_outputs
"""
import argparse, json, os, sys
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mcap_ros2_reader import read_mcap

NAV = {0: "MANUAL", 1: "ALTCTL", 2: "POSCTL", 4: "LOITER", 5: "RTL", 14: "OFFBOARD", 15: "STAB", 18: "LAND"}
R_CODE = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])     # optical -> body, as in aruco_landing.py
CAM_OFFSET = np.array([0.0, 0.0, -0.1])


def Rz(d):
    c, s = np.cos(np.radians(d)), np.sin(np.radians(d))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def Rq(q):
    w, x, y, z = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
                     np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                     np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], -2)


def summ(v):
    v = np.asarray(v)
    return {"n": int(v.size), "mean": float(v.mean()), "sd": float(v.std(ddof=1)), "median": float(np.median(v)),
            "p95": float(np.percentile(v, 95)), "max": float(v.max())}


def main(bag, out):
    os.makedirs(out, exist_ok=True)
    msgs, _, _ = read_mcap(bag)
    t0 = min(t for v in msgs.values() for t, _ in v) * 1e-9
    ap, at, lp, st = (msgs["/aruco/pose"], msgs["/fmu/out/vehicle_attitude"],
                      msgs["/fmu/out/vehicle_local_position_v1"], msgs["/fmu/out/vehicle_status_v1"])
    cam = msgs["/camera/camera_info"][0][1]
    res = {"bag": os.path.basename(bag), "duration_s": (max(t for v in msgs.values() for t, _ in v) * 1e-9 - t0),
           "message_counts": {k: len(v) for k, v in msgs.items()},
           "camera": {"width": cam["width"], "height": cam["height"], "fx": cam["k"][0], "fy": cam["k"][4],
                      "hfov_deg": float(np.degrees(2 * np.arctan(cam["width"] / 2 / cam["k"][0]))),
                      "vfov_deg": float(np.degrees(2 * np.arctan(cam["height"] / 2 / cam["k"][4]))),
                      "distortion": cam["d"]},
           "ekf_ref": {"ref_lat_1dp": round(lp[0][1]["ref_lat"], 1), "ref_lon_1dp": round(lp[0][1]["ref_lon"], 1)}}
    # phases
    phases, prev = [], None
    for t, m in st:
        k = (m["arming_state"], m["nav_state"], m["failsafe"])
        if k != prev:
            phases.append({"t_s": round(t * 1e-9 - t0, 1), "armed": m["arming_state"] == 2,
                           "mode": NAV.get(m["nav_state"], str(m["nav_state"])), "failsafe": bool(m["failsafe"])})
            prev = k
    res["phases"] = phases
    # arrays
    ta_hdr = np.array([m["header"]["stamp"]["sec"] + m["header"]["stamp"]["nanosec"] * 1e-9 for _, m in ap])
    ta_log = np.array([t * 1e-9 for t, _ in ap])
    P = np.array([[m["pose"]["position"][k] for k in "xyz"] for _, m in ap])
    O = np.array([[m["pose"]["orientation"][k] for k in "xyzw"] for _, m in ap])
    tq = np.array([m["timestamp_sample"] * 1e-6 for _, m in at])
    Q = np.array([m["q"] for _, m in at])
    tl = np.array([m["timestamp_sample"] * 1e-6 for _, m in lp])
    X = np.array([[m["x"], m["y"], m["z"]] for _, m in lp])
    VZ = np.array([m["vz"] for _, m in lp])
    tst = np.array([m["timestamp"] * 1e-6 for _, m in st])
    nav = np.array([m["nav_state"] for _, m in st])
    res["image_stamp_vs_record_time_s"] = summ(ta_log - ta_hdr)

    def qi(t):
        q = np.stack([np.interp(t, tq, Q[:, k]) for k in range(4)], -1)
        return q / np.linalg.norm(q, axis=1, keepdims=True)

    def solve(M, lag):
        t = ta_hdr + lag
        pn = np.einsum("nij,nj->ni", Rq(qi(t)), (M @ P.T).T + CAM_OFFSET)
        V = np.stack([np.interp(t, tl, X[:, k]) for k in range(3)], -1)
        return pn, V, V + pn

    tr = ta_log - t0          # receive time, used only to pick the self-calibration segments
    if SEGS:
        segs = SEGS
    else:  # two longest continuous tracking segments (gaps > 0.5 s split them)
        br = np.where(np.diff(tr) > 0.5)[0]
        st_, en_ = np.r_[0, br + 1], np.r_[br, len(tr) - 1]
        order = np.argsort(tr[en_] - tr[st_])[::-1][:2]
        segs = [(float(tr[st_[i]]), float(tr[en_[i]])) for i in order]
    res["self_calibration_segments_s"] = segs
    grid = []
    mounts = {f"rot{d}": Rz(d) @ R_CODE for d in (0, 90, 180, 270)}
    mounts.update({f"mirror_rot{d}": Rz(d) @ R_CODE @ np.diag([1, -1, 1]) for d in (0, 90, 180, 270)})
    for name, M in mounts.items():
        for lag in np.round(np.arange(-0.3, 1.31, 0.05), 2):
            _, _, MW = solve(M, lag)
            sc = [float(np.sqrt(MW[(tr >= a) & (tr <= b), 0].var() + MW[(tr >= a) & (tr <= b), 1].var())) for a, b in segs]
            grid.append((float(np.mean(sc)), name, float(lag)))
    grid.sort()
    best_by_mount = {}
    for sc, name, lag in grid:
        best_by_mount.setdefault(name, (sc, lag))
    res["self_calibration"] = {"criterion": "mean horizontal scatter (m) of estimated static marker position over the self-calibration segments",
                               "best": {"mount": grid[0][1], "lag_s": grid[0][2], "scatter_m": grid[0][0]},
                               "best_per_mount": {k: {"scatter_m": v[0], "lag_s": v[1]} for k, v in sorted(best_by_mount.items(), key=lambda kv: kv[1][0])}}
    M, lag = mounts["rot0"], grid[0][2] if grid[0][1] == "rot0" else 1.0
    pn, V, MW = solve(M, lag)
    tr = ta_hdr + lag - t0    # estimated capture time on the bag clock, used for everything below
    res["time_convention"] = ("detection time = image stamp + calibrated image-time offset, on the bag clock; "
                              "image stamps run %.3f s behind bag receive time" % float(np.mean(ta_log - ta_hdr)))
    raw = np.hypot(P[:, 0], P[:, 1])
    cor = np.hypot(pn[:, 0], pn[:, 1])
    k = np.clip(np.searchsorted(tst, ta_hdr + lag) - 1, 0, len(tst) - 1)
    mode = np.array([NAV.get(n, str(n)) for n in nav[k]])
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (qi(ta_hdr + lag)[:, 1] ** 2 + qi(ta_hdr + lag)[:, 2] ** 2), -1, 1)))
    windows = {"all_detections": (0, 1e9)}
    windows.update(WINDOWS)
    res["offsets_m"] = {}
    for name, (a, b) in windows.items():
        m = (tr >= a) & (tr <= b)
        res["offsets_m"][name] = {"raw_camera_frame": summ(raw[m]), "attitude_corrected": summ(cor[m]),
                                  "height_above_marker_m": summ(pn[m, 2]), "tilt_deg_mean": float(tilt[m].mean()),
                                  "detections_by_mode": {mo: int((mode[m] == mo).sum()) for mo in np.unique(mode[m])}}
        mo_ = m & (mode == "OFFBOARD")
        if mo_.any():
            res["offsets_m"][name]["offboard_only"] = {
                "raw_camera_frame": summ(raw[mo_]), "attitude_corrected": summ(cor[mo_]),
                "height_above_marker_m": summ(pn[mo_, 2]), "frac_within_0p15m": float((cor[mo_] < 0.15).mean()),
                "tilt_deg_mean": float(tilt[mo_].mean())}
    res["offsets_by_mode"] = {mo: summ(cor[mode == mo]) for mo in np.unique(mode)}
    res["detections_by_mode"] = {mo: int((mode == mo).sum()) for mo in np.unique(mode)}
    br = np.where(np.diff(tr) > 0.5)[0]
    st_, en_ = np.r_[0, br + 1], np.r_[br, len(tr) - 1]
    res["tracking_segments"] = [{"t0": float(tr[a]), "t1": float(tr[b]), "n": int(b - a + 1),
                                 "ground_level_ekf_z_m": float(MW[a:b + 1, 2].mean()),
                                 "height_above_marker_m": float(pn[a:b + 1, 2].mean()),
                                 "corrected_offset_mean_m": float(cor[a:b + 1].mean()),
                                 "frac_within_0p15m": float((cor[a:b + 1] < 0.15).mean()),
                                 "mode_majority": str(max(set(mode[a:b + 1]), key=list(mode[a:b + 1]).count))}
                                for a, b in zip(st_, en_)]
    off = mode == "OFFBOARD"
    res["offboard"] = {"detections": int(off.sum()), "frac_within_0p15m": float((cor[off] < 0.15).mean()) if off.any() else None}
    fa, fb = FINAL if FINAL else (float(tr[-1]) - 27.5, float(tr[-1]))
    fin = (tr >= fa) & (tr <= fb)
    mk = MW[fin, :2].mean(0)
    res["marker_xy_estimate_final_m"] = {"mean": mk.tolist(), "sd": MW[fin, :2].std(0).tolist()}
    # touchdown: last time before disarm when |vz| < 0.1 after descending, use position just before disarm
    disarm_t = next(p["t_s"] for p in phases[::-1] if not p["armed"])
    tlr = tl - t0
    m = (tlr > disarm_t - 3) & (tlr < disarm_t - 0.5)
    td = X[m, :2].mean(0)
    res["touchdown"] = {"disarm_t_s": disarm_t, "xy_m": td.tolist(), "offset_from_marker_estimate_m": float(np.hypot(*(td - mk))),
                        "note": "manual landing in POSCTL/STAB; marker estimate from final tracking period; "
                                "GNSS horizontal drift between last detection and touchdown adds uncertainty"}
    # tracking-loss events: how close the marker was to the image edge just before each loss
    fx, fy, cx, cy = cam["k"][0], cam["k"][4], cam["k"][2], cam["k"][5]
    W, H = cam["width"], cam["height"]
    u = fx * P[:, 0] / P[:, 2] + cx
    v = fy * P[:, 1] / P[:, 2] + cy
    hx = fx * 0.25 / P[:, 2]                                   # half marker (0.5 m) in px, for the marker size only
    # true marker outline: project the four corners using the detected pose (orientation included)
    x_, y_, z_, w_ = O.T
    RO = np.stack([np.stack([1 - 2 * (y_ * y_ + z_ * z_), 2 * (x_ * y_ - z_ * w_), 2 * (x_ * z_ + y_ * w_)], -1),
                   np.stack([2 * (x_ * y_ + z_ * w_), 1 - 2 * (x_ * x_ + z_ * z_), 2 * (y_ * z_ - x_ * w_)], -1),
                   np.stack([2 * (x_ * z_ - y_ * w_), 2 * (y_ * z_ + x_ * w_), 1 - 2 * (x_ * x_ + y_ * y_)], -1)], -2)
    CRN = np.array([[-.25, .25, 0], [.25, .25, 0], [.25, -.25, 0], [-.25, -.25, 0]])
    cc = np.einsum("nij,kj->nki", RO, CRN) + P[:, None, :]
    uc, vc = fx * cc[..., 0] / cc[..., 2] + cx, fy * cc[..., 1] / cc[..., 2] + cy
    margin = np.minimum.reduce([uc.min(1), W - uc.max(1), vc.min(1), H - vc.max(1)])
    ed = cc[:, 1] - cc[:, 0]
    alpha = (np.degrees(np.arctan2(ed[:, 1], ed[:, 0])) + 45) % 90 - 45   # marker rotation in the image, -45..45 deg
    res["marker_rotation_in_image_deg"] = {"abs_median": float(np.median(np.abs(alpha))),
                                           "abs_p95": float(np.percentile(np.abs(alpha), 95))}
    tanv = np.tan(np.radians(res["camera"]["vfov_deg"] / 2))
    gaps = np.where(np.diff(tr) > 1.0)[0]
    events = []
    for e in list(gaps) + [len(tr) - 1]:
        s = e
        while s > 0 and tr[e] - tr[s - 1] <= 0.5:
            s -= 1
        ecam = float(np.hypot(P[e, 0], P[e, 1]))
        al = float(np.radians(alpha[e]))
        mg = float(margin[s:e + 1].min())
        events.append({"t_s": float(tr[e]), "gap_after_s": float(tr[e + 1] - tr[e]) if e + 1 < len(tr) else None,
                       "range_m": float(P[e, 2]), "marker_px": float(2 * hx[e]),
                       "camera_offset_m": ecam, "marker_rotation_deg": float(alpha[e]),
                       "min_edge_margin_px_last_0p5s": mg,
                       "min_edge_margin_m_last_0p5s": mg * float(P[e, 2]) / fy,
                       "h_min_aligned_m": (ecam + 0.25) / tanv,
                       "h_min_actual_rotation_m": (ecam + 0.25 * (abs(np.cos(al)) + abs(np.sin(al)))) / tanv,
                       "h_min_any_rotation_m": (ecam + 0.25 * np.sqrt(2)) / tanv,
                       "mode": str(mode[e])})
    res["tracking_loss_events"] = events
    with open(os.path.join(out, f"{TAG}_results.json"), "w") as fh:
        json.dump(res, fh, indent=2)
    np.savez(os.path.join(out, f"{TAG}_series.npz"), tr=tr, raw=raw, cor=cor, hz=pn[:, 2], mode=mode, tilt=tilt,
             tl=tlr, z=X[:, 2], ground=MW[:, 2])

    # figure: raw vs corrected offset, final period, with mode shading
    fig, ax = plt.subplots(2, 1, figsize=(8, 4.6), sharex=True)
    mm = (tr >= FIG[0]) & (tr <= FIG[1])
    ax[0].plot(tr[mm], raw[mm], color="#7f8c8d", lw=1, label="raw camera-frame offset (as in report)")
    ax[0].plot(tr[mm], cor[mm], color="#1f4e79", lw=1.3, label="attitude-corrected horizontal offset")
    lo, hi = max(FIG[0], float(tr[mm].min())), min(FIG[1], float(tr[mm].max()))
    pt = [(p["t_s"], p["mode"]) for p in phases] + [(1e9, "")]
    for (a_, mo), (b_, _) in zip(pt[:-1], pt[1:]):
        if b_ <= lo or a_ >= hi:
            continue
        x0, x1 = max(a_, lo), min(b_, hi)
        if mo == "OFFBOARD":
            for axx in ax:
                axx.axvspan(x0, x1, color="#1f4e79", alpha=0.08, lw=0)
        ax[0].text(x0 + 0.2, 0.93 * YMAX, mo, fontsize=7, color="#1f4e79" if mo == "OFFBOARD" else "#4a4a4a")
    ax[0].set_ylabel("Offset (m)")
    ax[0].set_ylim(0, YMAX)
    ax[0].set_xlim(lo - 0.5, hi + 0.5)
    ax[0].legend(fontsize=7, frameon=False, loc="lower left")
    ax[1].plot(tr[mm], pn[mm, 2], color="#c0392b", lw=1)
    ax[1].set_ylabel("Height above\nmarker (m)")
    ax[1].set_xlabel("Time on the bag clock (s)")
    fig.suptitle(f"{TAG}: raw vs tilt-corrected marker offset (shaded = OFFBOARD)", fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(out, f"fig_{TAG}_corrected_offset.png"), dpi=300)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(8, 3))
    ax.plot(tlr, -X[:, 2], color="#4a4a4a", lw=1, label="EKF altitude (−z), as in report Fig. 5.7")
    ax.scatter(tr, -MW[:, 2], s=3, color="#c0392b", label="ground level implied by marker (−z of marker)")
    ax.set_xlabel("Time since bag start (s)")
    ax.set_ylabel("m (EKF frame, up +)")
    ax.legend(fontsize=7, frameon=False)
    ax.set_title(f"{TAG}: EKF altitude and the ground level implied by the marker", fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(out, f"fig_{TAG}_ground_drift.png"), dpi=300)
    plt.close(fig)
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--out", default="stage_a_outputs")
    ap.add_argument("--tag", default="bag")
    ap.add_argument("--segments", default="", help="self-calibration segments, e.g. 359:383,641:668.5 (default: two longest)")
    ap.add_argument("--windows", default="", help="named windows, e.g. report:641:658,final:641:668.5")
    ap.add_argument("--final", default="", help="final tracking window a:b (default: last 27.5 s of detections)")
    ap.add_argument("--fig", default="", help="figure time window a:b")
    ap.add_argument("--ymax", type=float, default=0.75)
    a = ap.parse_args()
    TAG = a.tag
    SEGS = [tuple(map(float, s.split(":"))) for s in a.segments.split(",")] if a.segments else None
    WINDOWS = {w.split(":")[0]: (float(w.split(":")[1]), float(w.split(":")[2])) for w in a.windows.split(",")} if a.windows else {}
    FINAL = tuple(map(float, a.final.split(":"))) if a.final else None
    FIG = tuple(map(float, a.fig.split(":"))) if a.fig else (0.0, 1e9)
    YMAX = a.ymax
    main(a.bag, a.out)
