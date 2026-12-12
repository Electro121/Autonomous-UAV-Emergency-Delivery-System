#!/usr/bin/env python3
"""GNSS receiver health per ULog (Supplementary Table S2), from PX4's vehicle_gps_position topic.

Usage: python3 gnss_health.py --logs ulogs --out stage_a_outputs
"""
import argparse, csv, glob, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ulog_reader import ULog

JAMMING_MITIGATED = 2   # SensorGps.msg: 0 unknown, 1 OK, 2 mitigated, 3 detected


def main(logs, out):
    rows = []
    for f in sorted(glob.glob(os.path.join(logs, "log_*.ulg"))):
        g = ULog(f).get("vehicle_gps_position")
        fix = sorted(set(int(v) for v in g["fix_type"]))
        sats = np.asarray(g["satellites_used"])
        rows.append({"log": "log_" + os.path.basename(f)[4:6],
                     "fix_types": "-".join(map(str, fix)),
                     "sats": f"{int(sats.min())}-{int(sats.max())}",
                     "hdop": round(float(np.median(g["hdop"])), 2),
                     "vdop": round(float(np.median(g["vdop"])), 2),
                     "epv_median": round(float(np.median(g["epv"])), 2),
                     "epv_max": round(float(np.max(g["epv"])), 2),
                     "jam_state_mitigated_frac": round(float(np.mean(np.asarray(g["jamming_state"]) == JAMMING_MITIGATED)), 2),
                     "jam_indicator_median": int(np.median(g["jamming_indicator"])),
                     "noise_per_ms_median": int(np.median(g["noise_per_ms"])),
                     "alt_msl_first": round(float(g["altitude_msl_m"][0]), 2),
                     "msl_minus_ellipsoid": round(float(g["altitude_msl_m"][0] - g["altitude_ellipsoid_m"][0]), 2)})
    with open(os.path.join(out, "gnss_receiver_health.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", default="ulogs")
    ap.add_argument("--out", default="stage_a_outputs")
    a = ap.parse_args()
    main(a.logs, a.out)
