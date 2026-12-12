#!/usr/bin/env python3
"""
Stage A: ULog analysis of the real flights of 8 August 2026.

Reproduces every ULog-derived number in the Stage A audit. Depends only on numpy,
matplotlib and the bundled ulog_reader.py (no internet / pyulog required).

Usage:
    python3 stage_a_ulog_analysis.py --logs <folder with .ulg files> --out <output folder>

Outputs:
    ulog_flight_inventory.csv      one row per log: duration, airborne time, modes, end, events
    ulog_log53_summary.json        offboard flight: setpoint history, hold accuracy, tilt, descent
    fig_log53_height_sources.png   height from EKF, GPS and baro + modes + link losses (log 53)
    fig_ground_height_drift.png    GPS vs baro altitude at rest at the start of each log
"""
import argparse
import glob
import json
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ulog_reader import ULog  # noqa: E402

NAV = {0: "MANUAL", 1: "ALTCTL", 2: "POSCTL", 3: "MISSION", 4: "LOITER", 5: "RTL", 14: "OFFBOARD",
       15: "STAB", 17: "TAKEOFF", 18: "LAND", 20: "PRECLAND"}


def rel(u, ts):
    return (ts.astype(np.int64) - np.int64(u.start_timestamp)) / 1e6


def euler(a):
    q0, q1, q2, q3 = a["q[0]"], a["q[1]"], a["q[2]"], a["q[3]"]
    roll = np.degrees(np.arctan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 ** 2 + q2 ** 2)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (q0 * q2 - q3 * q1), -1, 1)))
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (q1 ** 2 + q2 ** 2), -1, 1)))
    return roll, pitch, tilt


def gps_alt(gp):
    return gp["altitude_msl_m"] if "altitude_msl_m" in gp else gp["alt"] / 1e3


def link_losses(u):
    out, start = [], None
    for ts, _, m in u.logged:
        t = (ts - u.start_timestamp) / 1e6
        if "Connection to ground station lost" in m:
            start = t
        if "GCS connection regained" in m and start is not None:
            out.append((round(start, 1), round(t, 1)))
            start = None
    if start is not None:
        out.append((round(start, 1), None))
    return out


def inventory(files):
    rows = []
    for f in files:
        u = ULog(f)
        lp, vs, ld = u.get("vehicle_local_position"), u.get("vehicle_status"), u.get("vehicle_land_detected")
        gp, ad = u.get("vehicle_gps_position"), u.get("vehicle_air_data")
        msgs = [m.strip() for _, _, m in u.logged]
        tl = rel(u, lp["timestamp"])
        # airborne time from land detector
        tld, landed = rel(u, ld["timestamp"]), ld["landed"].astype(int)
        tld[0] = max(tld[0], 0.0)
        air = 0.0
        for i in range(len(landed) - 1):
            if landed[i] == 0:
                air += tld[i + 1] - tld[i]
        if landed[-1] == 0:
            air += tl[-1] - tld[-1]
        modes = []
        for n in vs["nav_state"]:
            name = NAV.get(int(n), str(int(n)))
            if not modes or modes[-1] != name:
                modes.append(name)
        ending = next((m for m in reversed(msgs) if m.startswith("[commander] Disarmed")), "")
        ga = gps_alt(gp)
        rows.append({
            "log": os.path.basename(f), "sd_card_name": next((m.split("/")[-1] for m in msgs if "Opened full log" in m), ""),
            "boot_time_utc_us": u.info.get("boot_time_utc_us"),
            "duration_s": round(float(tl[-1]), 1), "airborne_s": round(float(air), 1),
            "took_off": any("Takeoff detected" in m for m in msgs),
            "armed_by": "companion (external command)" if any("Armed by external command" in m for m in msgs) else "RC switch",
            "modes": " > ".join(modes), "ended_by": ending.replace("[commander] ", ""),
            "failsafe": any("Failsafe activated" in m for m in msgs),
            "gcs_link_losses_s": link_losses(u),
            "gps_alt_at_rest_start_m": round(float(ga[0]), 2), "baro_alt_at_rest_start_m": round(float(ad["baro_alt_meter"][0]), 2),
            "max_climb_gps_m": round(float(ga.max() - ga[0]), 1), "max_climb_baro_m": round(float(ad["baro_alt_meter"].max() - ad["baro_alt_meter"][0]), 1),
            "ekf_ground_z_start_m": round(float(lp["z"][0]), 2),
            "gps_sats_min": int(gp["satellites_used"].min()), "gps_eph_median_m": round(float(np.median(gp["eph"])), 2),
            "max_tilt_deg": round(float(euler(u.get("vehicle_attitude"))[2].max()), 1),
        })
    return rows


def log53(f, out):
    u = ULog(f)
    lp, sp, ob = u.get("vehicle_local_position"), u.get("trajectory_setpoint"), u.get("offboard_control_mode")
    tl, ts, to = rel(u, lp["timestamp"]), rel(u, sp["timestamp"]), rel(u, ob["timestamp"])
    fs_t = next((ts_ - u.start_timestamp) / 1e6 for ts_, _, m in u.logged if "Failsafe activated" in m)
    off = ts < fs_t
    res = {"failsafe_t_s": round(fs_t, 1), "last_offboard_msg_t_s": round(float(to[-1]), 2),
           "COM_OF_LOSS_T_s": u.params.get("COM_OF_LOSS_T"), "COM_OBL_RC_ACT": u.params.get("COM_OBL_RC_ACT"),
           "EKF2_HGT_REF": u.params.get("EKF2_HGT_REF"), "EKF2_RNG_CTRL": u.params.get("EKF2_RNG_CTRL"),
           "distinct_position_setpoints_in_offboard": sorted({(float(a), float(b), float(c)) for a, b, c in
                                                               zip(sp["position[0]"][off], sp["position[1]"][off], sp["position[2]"][off])
                                                               if not np.isnan(a)}),
           "ground_z_at_arm_m": round(float(lp["z"][0]), 2)}
    m = (tl > 15) & (tl < fs_t)
    eh = np.hypot(lp["x"][m] - 0.0, lp["y"][m] - 0.0)
    ez = lp["z"][m] + 5.0
    res["hold_window_s"] = [15, round(fs_t, 1)]
    res["hold_horiz_err_vs_setpoint_m"] = {"mean": float(eh.mean()), "sd": float(eh.std(ddof=1)), "median": float(np.median(eh)),
                                           "p95": float(np.percentile(eh, 95)), "max": float(eh.max()), "n": int(m.sum())}
    res["hold_vert_err_vs_setpoint_m"] = {"mean": float(ez.mean()), "sd": float(ez.std(ddof=1)), "maxabs": float(abs(ez).max())}
    a = u.get("vehicle_attitude")
    ta = rel(u, a["timestamp"])
    roll, pitch, tilt = euler(a)
    ma = (ta > 15) & (ta < fs_t)
    res["hold_attitude_deg"] = {"roll_mean": float(roll[ma].mean()), "pitch_mean": float(pitch[ma].mean()),
                                "pitch_sd": float(pitch[ma].std()), "tilt_mean": float(tilt[ma].mean()), "tilt_max": float(tilt[ma].max())}
    res["tilt_induced_camera_offset_m"] = {"at_3.8m": float(3.8 * np.tan(np.radians(tilt[ma].mean()))),
                                           "at_height_16m": float(16 * np.tan(np.radians(tilt[ma].mean())))}
    gp, ad = u.get("vehicle_gps_position"), u.get("vehicle_air_data")
    res["climb_m"] = {"ekf": float(lp["z"][0] - lp["z"].min()), "gps": float(gps_alt(gp).max() - gps_alt(gp)[0]),
                      "baro": float(ad["baro_alt_meter"].max() - ad["baro_alt_meter"][0])}
    md = (tl > fs_t)
    land_t = next((ts_ - u.start_timestamp) / 1e6 for ts_, _, m_ in u.logged if "Landing detected" in m_)
    md = (tl > fs_t) & (tl < land_t)
    res["post_failsafe_descent"] = {"mean_vz_mps": float(lp["vz"][md].mean()), "max_vz_mps": float(lp["vz"][md].max()),
                                    "landing_detected_t_s": round(land_t, 1)}
    ms = u.get("manual_control_setpoint")
    mm = rel(u, ms["timestamp"]) > fs_t
    res["pilot_throttle_after_failsafe"] = [float(ms["throttle"][mm].min()), float(ms["throttle"][mm].max())]
    res["touchdown_from_takeoff_point_m"] = float(np.hypot(lp["x"][-1] - lp["x"][0], lp["y"][-1] - lp["y"][0]))
    bs = u.get("battery_status")
    tb = rel(u, bs["timestamp"])
    mb = (tb > 15) & (tb < fs_t)
    res["hover_electrical"] = {"current_A": float(bs["current_a"][mb].mean()), "voltage_V": float(bs["voltage_v"][mb].mean()),
                               "power_W": float((bs["current_a"][mb] * bs["voltage_v"][mb]).mean()),
                               "note": "no payload; all-up mass ~3.8 kg (frame 2.5 kg + battery 1.3 kg), per authors 19 Oct 2026"}
    res["gcs_link_losses_s"] = link_losses(u)

    # figure
    fig, ax = plt.subplots(figsize=(8, 3.4))
    ga = gps_alt(gp)
    tg, tad = rel(u, gp["timestamp"]), rel(u, ad["timestamp"])
    ax.plot(tl, lp["z"][0] - lp["z"], color="#1f4e79", lw=1.2, label="EKF height above take-off")
    ax.plot(tg, ga - ga[0], color="#b9770e", lw=1, label="GPS altitude change")
    ax.plot(tad, ad["baro_alt_meter"] - ad["baro_alt_meter"][0], color="#7f8c8d", lw=1, label="Baro altitude change")
    ax.axhline(5, color="#c0392b", ls="--", lw=0.9)
    ax.text(1, 5.6, "intended hover height 5 m", color="#c0392b", fontsize=7)
    ax.axvspan(0, fs_t, color="#1f4e79", alpha=0.06, lw=0)
    ax.text(20, 1.5, "OFFBOARD, setpoint (0, 0, −5) m local", fontsize=7, color="#1f4e79")
    ax.text(fs_t + 0.5, 1.5, "POSCTL\n(manual descent)", fontsize=7)
    for s, e in res["gcs_link_losses_s"]:
        ax.plot([s, e if e else tl[-1]], [-2.2, -2.2], color="k", lw=3)
    ax.text(19, -1.6, "ground-station telemetry lost", fontsize=7)
    ax.set_xlabel("Time since arming (s)")
    ax.set_ylabel("Height (m)")
    ax.set_ylim(-3.5, 19)
    ax.legend(fontsize=7, loc="upper right", frameon=False)
    ax.set_title("log_53 (only offboard flight): commanded 5 m, flown ~16 m above ground", fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "fig_log53_height_sources.png"), dpi=300)
    plt.close(fig)
    return res


def baro_summary(files):
    """Barometer behaviour per log: spread at rest, high-frequency noise and drift vs GPS in flight."""
    out = []
    for f in files:
        u = ULog(f)
        ad, gp, ld = u.get("vehicle_air_data"), u.get("vehicle_gps_position"), u.get("vehicle_land_detected")
        ta, tg, tl = rel(u, ad["timestamp"]), rel(u, gp["timestamp"]), rel(u, ld["timestamp"])
        b, g = ad["baro_alt_meter"], gps_alt(gp)
        landed = ld["landed"].astype(int)
        tko = tl[np.where(landed == 0)[0][0]] if (landed == 0).any() else ta[-1]
        rest = ta < max(tko, 0.5)
        row = {"log": os.path.basename(f)[:6], "baro_rest_spread_m": float(np.ptp(b[rest])) if rest.sum() > 1 else None}
        air = (ta > tko + 8) & (ta < ta[-1] - 8)
        if air.sum() > 60:
            gi = np.interp(ta, tg, g)
            k = max(1, int(2.0 / np.median(np.diff(ta))))   # 2 s moving average removed -> high-frequency part

            def hf(x):
                return (x - np.convolve(x, np.ones(k) / k, "same"))[k:-k]
            row.update({"baro_hf_sd_m": float(np.std(hf(b[air]))), "gps_hf_sd_m": float(np.std(hf(gi[air]))),
                        "max_baro_minus_gps_change_m": float(np.max(np.abs((b[air] - b[air][0]) - (gi[air] - gi[air][0]))))})
        out.append(row)
    return out


def ground_drift_fig(rows, out):
    fig, ax = plt.subplots(figsize=(8, 3))
    lab = [r["log"][4:6] for r in rows]
    x = np.arange(len(rows))
    ax.plot(x, [r["gps_alt_at_rest_start_m"] for r in rows], "o-", color="#b9770e", label="GPS altitude (MSL) at arming")
    ax.plot(x, [r["baro_alt_at_rest_start_m"] for r in rows], "s-", color="#7f8c8d", label="Baro altitude at arming")
    boots = [r["boot_time_utc_us"] for r in rows]
    for i in range(1, len(rows)):
        if abs(boots[i] - boots[i - 1]) > 60e6:   # logged boot time jitters by < 1 s within one power-on
            ax.axvline(i - 0.5, color="k", lw=0.6, ls=":")
    ax.set_xticks(x, [f"log {l}" for l in lab], fontsize=7)
    ax.set_ylabel("Altitude (m)")
    ax.legend(fontsize=7, frameon=False)
    ax.set_title("Vehicle at rest before each arming: GPS altitude varied by ~17 m within a power-on, baro by 2–5 m\n(dotted line = new power-on session)", fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "fig_ground_height_drift.png"), dpi=300)
    plt.close(fig)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", default="ulogs")
    ap.add_argument("--out", default="stage_a_outputs")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    files = sorted(glob.glob(os.path.join(a.logs, "*.ulg")), key=lambda p: int(os.path.basename(p).split("_")[1]))
    rows = inventory(files)
    import csv
    with open(os.path.join(a.out, "ulog_flight_inventory.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    ground_drift_fig(rows, a.out)
    f53 = [f for f in files if os.path.basename(f).startswith("log_53")][0]
    r53 = log53(f53, a.out)
    u53 = ULog(f53)
    bh, bb = u53.get("estimator_aid_src_baro_hgt"), u53.get("estimator_baro_bias")
    r53["baro_fusion"] = {"fused_frac": float(bh["fused"].mean()), "rejected_frac": float(bh["innovation_rejected"].mean()),
                          "ekf_baro_bias_start_m": float(bb["bias"][0]), "ekf_baro_bias_end_m": float(bb["bias"][-1])}
    ad, gp = u53.get("vehicle_air_data"), u53.get("vehicle_gps_position")
    ta, tg = rel(u53, ad["timestamp"]), rel(u53, gp["timestamp"])
    m = (ta > 15) & (ta < r53["failsafe_t_s"])
    gi = np.interp(ta, tg, gps_alt(gp))
    r53["baro_low_in_hover_vs_gps_m"] = float(np.mean((gi[m] - gi[0]) - (ad["baro_alt_meter"][m] - ad["baro_alt_meter"][0])))
    r53["setpoint_start_offset_m"] = float(np.hypot(*[u53.get("vehicle_local_position")[k][0] for k in ("x", "y")]))
    baro = baro_summary(files)
    with open(os.path.join(a.out, "ulog_baro_summary.json"), "w") as fh:
        json.dump(baro, fh, indent=2)
    print(json.dumps(baro, indent=2))
    with open(os.path.join(a.out, "ulog_log53_summary.json"), "w") as fh:
        json.dump(r53, fh, indent=2, default=float)
    for r in rows:
        print(r)
    print(json.dumps(r53, indent=2, default=float))
