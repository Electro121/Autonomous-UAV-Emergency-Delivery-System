#!/usr/bin/env python3
"""
Manuscript figures (Figs 3-11) for the Drones submission, regenerated from the raw logs and the
outputs of stage_a_ulog_analysis.py and bag_analysis.py, in one consistent style at 600 dpi.

Usage (from the folder holding the scripts):
    python3 stage_a_ulog_analysis.py --logs ulogs --out stage_a_outputs
    python3 bag_analysis.py ... (see README; produces bag1849_* and bag1906_*)
    python3 make_figures.py --sim . --logs ulogs --res stage_a_outputs --out figures
"""
import argparse, glob, json, os, sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ulog_reader import ULog

# palette: reference categorical slots 1-4 (validated: CVD dE >= 9.2; aqua always paired with a label / line style)
BLUE, ORANGE, AQUA, YELLOW = "#2a78d6", "#eb6834", "#1baf7a", "#eda100"
INK, INK2, GRID = "#2b2b2b", "#6b6b6b", "#e6e6e3"
MODE_COL = {"OFFBOARD": BLUE, "POSCTL": ORANGE, "STAB": AQUA, "ALTCTL": YELLOW}
W_FULL = 6.7  # inches, MDPI full text width

plt.rcParams.update({
    "font.size": 8, "axes.titlesize": 8, "axes.labelsize": 8, "legend.fontsize": 7,
    "xtick.labelsize": 7, "ytick.labelsize": 7, "axes.edgecolor": INK2, "axes.labelcolor": INK,
    "xtick.color": INK2, "ytick.color": INK2, "text.color": INK, "axes.spines.top": False,
    "axes.spines.right": False, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
    "lines.linewidth": 1.2, "legend.frameon": False, "savefig.dpi": 600, "figure.dpi": 150,
})
P = "/fmu/out/vehicle_local_position/"


def save(fig, out, name):
    fig.tight_layout()
    fig.savefig(os.path.join(out, name + ".png"))
    plt.close(fig)


def rel(u, t):
    return (t.astype(np.int64) - np.int64(u.start_timestamp)) / 1e6


def gps_alt(gp):
    return gp["altitude_msl_m"] if "altitude_msl_m" in gp else gp["alt"] / 1e3


# ---------------- Fig 3: simulated landings ----------------
def fig3(sim, out):
    runs = [("Simulated_Flight_land_art_multirotor.csv", "Multirotor, clean", BLUE, "-"),
            ("Simulated_Flight_noise_land_art.csv", "Multirotor, camera noise", ORANGE, "--"),
            ("Simulated_Flight_vtol_land_art.csv", "VTOL, clean", AQUA, ":")]
    fig, ax = plt.subplots(1, 2, figsize=(W_FULL, 2.6), gridspec_kw={"width_ratios": [1, 1.4]})
    for fn, lab, c, ls in runs:
        d = pd.read_csv(os.path.join(sim, fn))[["__time", P + "x", P + "y", P + "z", P + "dist_bottom"]].dropna()
        t = d["__time"].values - d["__time"].values[0]
        x, y, z, db = d[P + "x"].values, d[P + "y"].values, d[P + "z"].values, d[P + "dist_bottom"].values
        i = np.where(db < 0.25)[0][0]
        ax[0].plot(y, x, color=c, ls=ls, label=lab)
        ax[0].plot(y[i], x[i], "o", color=c, ms=4)
        ax[1].plot(t, -z, color=c, ls=ls, label=lab)
    ax[0].plot(0, 0, marker="s", ms=7, mfc="none", mec=INK, mew=1)
    ax[0].annotate("marker\n(origin)", (0, 0), (0.6, 0.6), fontsize=7, color=INK2)
    ax[0].set_xlabel("East, y (m)")
    ax[0].set_ylabel("North, x (m)")
    ax[0].set_aspect("equal", adjustable="datalim")
    ax[0].set_title("(a) Horizontal path; dot = touchdown", loc="left")
    ax[1].set_xlabel("Time since log start (s)")
    ax[1].set_ylabel("Height above origin (m)")
    ax[1].set_title("(b) Height", loc="left")
    ax[1].legend(loc="upper right")
    save(fig, out, "Fig3_sim_landings")


# ---------------- Fig 4: field flights overview ----------------
def fig4(logs, res, out):
    NAV = {1: "ALTCTL", 2: "POSCTL", 14: "OFFBOARD", 15: "STAB"}
    rows = []
    for f in sorted(glob.glob(os.path.join(logs, "*.ulg")), key=lambda p: int(os.path.basename(p).split("_")[1])):
        u = ULog(f)
        ld = u.get("vehicle_land_detected")
        if (ld["landed"] == 0).sum() == 0:
            continue
        vs = u.get("vehicle_status")
        t, nav = rel(u, vs["timestamp"]), vs["nav_state"]
        t[0] = max(t[0], 0)
        end = float(rel(u, u.get("vehicle_local_position")["timestamp"])[-1])
        segs = []
        for k in range(len(t)):
            t1 = t[k + 1] if k + 1 < len(t) else end
            m_ = NAV.get(int(nav[k]), "other")
            if segs and segs[-1][2] == m_:
                segs[-1] = (segs[-1][0], t1, m_)      # merge consecutive samples of one mode
            else:
                segs.append((t[k], t1, m_))
        msgs = " ".join(m for _, _, m in u.logged)
        outc = ("failure-detector disarm" if "Disarmed by failsafe" in msgs else
                "offboard loss → manual landing" if "Failsafe activated" in msgs else "manual flight")
        rows.append((f"8 Aug, log {os.path.basename(f)[4:6]}", segs, outc))
    for tag, lab in [("bag1849", "Session 2, flight A"), ("bag1906", "Session 2, flight B")]:
        d = json.load(open(os.path.join(res, f"{tag}_results.json")))
        ph = d["phases"]
        disarm = d["touchdown"]["disarm_t_s"]
        arm = max(p["t_s"] for i, p in enumerate(ph)
                  if p["armed"] and i > 0 and not ph[i - 1]["armed"] and p["t_s"] < disarm)
        segs = []
        pts = [p for p in ph if arm <= p["t_s"] < disarm]
        for k, p in enumerate(pts):
            t1 = pts[k + 1]["t_s"] if k + 1 < len(pts) else disarm
            segs.append((p["t_s"] - arm, t1 - arm, p["mode"]))
        rows.append((lab, segs, "offboard loss → manual landing"))
    fig, ax = plt.subplots(figsize=(W_FULL, 3.0))
    for i, (lab, segs, outc) in enumerate(rows[::-1]):
        for a, b, m in segs:
            ax.barh(i, b - a, left=a, height=0.6, color=MODE_COL.get(m, GRID), edgecolor="white", linewidth=0.8)
        ax.text(max(s[1] for s in segs) + 5, i, outc, va="center", fontsize=6.5, color=INK2)
    ax.set_yticks(range(len(rows)), [r[0] for r in rows[::-1]])
    ax.set_xlabel("Time since arming (s)")
    ax.grid(axis="y", visible=False)
    ax.set_xlim(0, 520)
    for m, c in MODE_COL.items():
        ax.barh(-10, 0, color=c, label=m)
    ax.set_ylim(-0.6, len(rows) - 0.4)
    ax.legend(ncol=4, loc="upper center", bbox_to_anchor=(0.5, 1.12))
    save(fig, out, "Fig4_field_flights")


# ---------------- Fig 5: GPS vs baro at rest ----------------
def fig5(res, out):
    inv = pd.read_csv(os.path.join(res, "ulog_flight_inventory.csv"))
    x = np.arange(len(inv))
    fig, ax = plt.subplots(figsize=(W_FULL, 2.4))
    ax.plot(x, inv.gps_alt_at_rest_start_m, "o-", color=ORANGE, label="GNSS altitude (MSL)")
    ax.plot(x, inv.baro_alt_at_rest_start_m, "s--", color=BLUE, label="Barometric altitude")
    b = inv.boot_time_utc_us.values
    for i in range(1, len(b)):
        if abs(b[i] - b[i - 1]) > 60e6:
            ax.axvline(i - 0.5, color=INK2, lw=0.8, ls=":")
            ax.text(i - 0.45, 1, "power cycle", fontsize=6.5, color=INK2)
    ax.set_xticks(x, [f"{s[4:6]}" for s in inv.log])
    ax.set_xlabel("Log number (8 Aug 2026), vehicle at rest before arming")
    ax.set_ylabel("Altitude (m)")
    ax.legend(loc="lower right")
    save(fig, out, "Fig5_gnss_baro_at_rest")


# ---------------- Fig 6: log 53 heights ----------------
def fig6(logs, res, out):
    f = [p for p in glob.glob(os.path.join(logs, "*.ulg")) if os.path.basename(p).startswith("log_53")][0]
    u = ULog(f)
    lp, gp, ad = u.get("vehicle_local_position"), u.get("vehicle_gps_position"), u.get("vehicle_air_data")
    s = json.load(open(os.path.join(res, "ulog_log53_summary.json")))
    fig, ax = plt.subplots(figsize=(W_FULL, 2.5))
    ax.plot(rel(u, lp["timestamp"]), lp["z"][0] - lp["z"], color=BLUE, label="EKF")
    ga = gps_alt(gp)
    ax.plot(rel(u, gp["timestamp"]), ga - ga[0], color=ORANGE, ls="--", label="GNSS")
    ax.plot(rel(u, ad["timestamp"]), ad["baro_alt_meter"] - ad["baro_alt_meter"][0], color=AQUA, ls=":", label="Barometer")
    ax.axhline(5, color=INK2, lw=0.8, ls="-.")
    ax.text(1, 5.5, "intended hover height (5 m)", fontsize=6.5, color=INK2)
    fs = s["failsafe_t_s"]
    ax.axvspan(0, fs, color=BLUE, alpha=0.06, lw=0)
    ax.text(14, 1.2, "OFFBOARD, setpoint (0, 0, −5) m", fontsize=6.5, color=BLUE)
    ax.text(fs + 0.8, 1.2, "Position mode,\nmanual descent", fontsize=6.5, color=INK2)
    for a, b in s["gcs_link_losses_s"]:
        ax.plot([a, b], [-2, -2], color=INK, lw=2.5, solid_capstyle="butt")
        ax.text(a, -3.4, "ground-station telemetry lost", fontsize=6.5, color=INK2)
    ax.set_ylim(-4, 19)
    ax.set_xlabel("Time since arming (s)")
    ax.set_ylabel("Height change since arming (m)")
    ax.legend(loc="upper right", ncol=3)
    save(fig, out, "Fig6_log53_height")


# ---------------- Fig 7: flight A ground level ----------------
def fig7(res, out):
    d = np.load(os.path.join(res, "bag1849_series.npz"), allow_pickle=True)
    fig, ax = plt.subplots(figsize=(W_FULL, 2.4))
    ax.plot(d["tl"], -d["z"], color=BLUE, lw=0.9, label="EKF altitude (−z)")
    ax.scatter(d["tr"], -d["ground"], s=2, color=ORANGE, label="Ground level implied by the marker", zorder=3)
    r = json.load(open(os.path.join(res, "bag1849_results.json")))
    ph = r["phases"] + [{"t_s": 1e9, "mode": "", "armed": False}]
    for p, q in zip(ph[:-1], ph[1:]):
        if p["mode"] == "OFFBOARD":
            ax.axvspan(p["t_s"], q["t_s"], color=BLUE, alpha=0.07, lw=0)
            ax.text(p["t_s"] + 3, -7.4, "OFFBOARD", fontsize=6.5, color=BLUE)
    arm = max(p["t_s"] for i, p in enumerate(r["phases"]) if p["armed"] and i > 0 and not r["phases"][i - 1]["armed"])
    for t_, lab in [(arm, "take-off"), (r["touchdown"]["disarm_t_s"], "disarm")]:
        ax.axvline(t_, color=INK2, lw=0.8, ls=":")
        ax.text(t_ - 2, 7.6, lab, fontsize=6.5, color=INK2, ha="right")
    ax.text(5, 7.6, "on the ground", fontsize=6.5, color=INK2)
    ax.set_xlabel("Time since recording start (s)")
    ax.set_ylabel("Height in EKF frame (m)")
    ax.set_ylim(-8, 8.5)
    ax.legend(loc="upper left", bbox_to_anchor=(0.01, 0.9))
    save(fig, out, "Fig7_flightA_ground_level")


def offset_panel(res, tag, fig_win, out, name, ymax, legend_loc="upper center", legend_anchor=None):
    d = np.load(os.path.join(res, f"{tag}_series.npz"), allow_pickle=True)
    r = json.load(open(os.path.join(res, f"{tag}_results.json")))
    tr, raw, cor, hz = d["tr"], d["raw"], d["cor"], d["hz"]
    m = (tr >= fig_win[0]) & (tr <= fig_win[1])
    fig, ax = plt.subplots(2, 1, figsize=(W_FULL, 3.6), sharex=True)
    gaps = np.where(np.diff(tr[m]) > 0.5)[0]

    def broken(axx, y, **kw):
        xs, ys = tr[m].astype(float), y[m].astype(float)
        for g in gaps[::-1]:
            xs = np.insert(xs, g + 1, np.nan)
            ys = np.insert(ys, g + 1, np.nan)
        axx.plot(xs, ys, **kw)
    broken(ax[0], raw, color=ORANGE, ls="--", lw=1, label="Raw camera-frame offset")
    broken(ax[0], cor, color=BLUE, label="Attitude-corrected horizontal offset")
    ax[0].axhline(0.15, color=INK2, lw=0.8, ls=":")
    ax[0].text(fig_win[0] + 0.3, 0.165, "0.15 m centring threshold", fontsize=6.5, color=INK2)
    broken(ax[1], hz, color=INK)
    ph = r["phases"] + [{"t_s": 1e9, "mode": ""}]
    for p, q in zip(ph[:-1], ph[1:]):
        if p["mode"] == "OFFBOARD" and q["t_s"] > fig_win[0] and p["t_s"] < fig_win[1]:
            for axx in ax:
                axx.axvspan(max(p["t_s"], fig_win[0]), min(q["t_s"], fig_win[1]), color=BLUE, alpha=0.07, lw=0)
            ax[0].text(max(p["t_s"], fig_win[0]) + 0.3, ymax * 0.92, "OFFBOARD", fontsize=6.5, color=BLUE)
    ax[0].set_ylim(0, ymax)
    ax[0].set_ylabel("Offset (m)")
    ax[0].legend(loc=legend_loc, bbox_to_anchor=legend_anchor)
    ax[1].set_ylabel("Height above marker (m)")
    ax[1].set_xlabel("Time since recording start (s); gaps = marker not detected")
    save(fig, out, name)


# ---------------- Fig 9: threshold attainment ----------------
def fig9(res, out):
    fig, ax = plt.subplots(figsize=(W_FULL * 0.62, 2.6))
    for tag, lab, c, ls in [("bag1849", "Flight A", BLUE, "-"), ("bag1906", "Flight B", ORANGE, "--")]:
        d = np.load(os.path.join(res, f"{tag}_series.npz"), allow_pickle=True)
        v = np.sort(d["cor"][d["mode"] == "OFFBOARD"])
        f = (v < 0.15).mean()
        ax.step(v, np.arange(1, len(v) + 1) / len(v), where="post", color=c, ls=ls, label=f"{lab} (n = {len(v)}; {100 * f:.0f}% < 0.15 m)")
    ax.axvline(0.15, color=INK2, lw=0.8, ls=":")
    ax.text(0.16, 0.05, "descent allowed\nbelow 0.15 m", fontsize=6.5, color=INK2)
    ax.set_xlim(0, 1.1)
    ax.set_xlabel("Attitude-corrected horizontal offset under OFFBOARD (m)")
    ax.set_ylabel("Cumulative fraction of detections")
    ax.legend(loc="lower right")
    save(fig, out, "Fig9_threshold_attainment")


# ---------------- Fig 11: tracking-loss geometry ----------------
def fig11(res, out):
    fig, ax = plt.subplots(figsize=(W_FULL * 0.62, 2.6))
    for tag, lab, c, mk in [("bag1849", "Flight A", BLUE, "o"), ("bag1906", "Flight B", ORANGE, "s")]:
        ev = json.load(open(os.path.join(res, f"{tag}_results.json")))["tracking_loss_events"]
        ax.scatter([e["range_m"] for e in ev], [e["min_edge_margin_px_last_0p5s"] for e in ev], s=22, marker=mk,
                   facecolor="none", edgecolor=c, linewidth=1.1, label=lab)
    ax.axhspan(0, 10, color=ORANGE, alpha=0.12, lw=0)
    ax.text(4.8, 13, "marker corner within 10 px of image edge", fontsize=6.5, color=INK2)
    ax.set_xlim(0, 11)
    ax.set_ylim(0, 180)
    ax.set_xlabel("Camera-to-marker range at loss (m)")
    ax.set_ylabel("Min. distance of marker\ncorner to image edge (px)")
    ax.legend(loc="upper left", bbox_to_anchor=(0.0, 0.88))
    save(fig, out, "Fig11_tracking_loss")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", default=".")
    ap.add_argument("--logs", default="ulogs")
    ap.add_argument("--res", default="stage_a_outputs")
    ap.add_argument("--out", default="figures")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    fig3(a.sim, a.out)
    fig4(a.logs, a.res, a.out)
    fig5(a.res, a.out)
    fig6(a.logs, a.res, a.out)
    fig7(a.res, a.out)
    offset_panel(a.res, "bag1849", (639, 671), a.out, "Fig8_flightA_offset", 0.85)
    fig9(a.res, a.out)
    offset_panel(a.res, "bag1906", (216, 249), a.out, "Fig10_flightB_offset", 1.45, legend_anchor=(0.58, 1.0))
    fig11(a.res, a.out)
    print("figures written to", a.out)
