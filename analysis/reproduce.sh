#!/usr/bin/env bash
# Re-run every analysis and regenerate all result files and Figures 3-11 into analysis/work
# (paths adapted from the Zenodo deposit layout to this repository layout)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"          # analysis/
root="$(cd "$here/.." && pwd)"                  # repository root
w="$here/work"; rm -rf "$w"; mkdir -p "$w/derived" "$w/figures" "$w/bags"
cd "$w"
ln -s "$root/data/ulogs" ulogs
for f in "$root"/simulation/runs/*.csv "$root"/data/flightA_csv_exports/*.csv; do ln -s "$f" .; done
ln -s "$root/data/bags/flightA_rosbag2_2026_08_26-18_49_01_0.mcap" bags/rosbag2_2026_08_26-18_49_01_0.mcap
ln -s "$root/data/bags/flightB_rosbag2_2026_08_26-19_06_45_0.mcap" bags/rosbag2_2026_08_26-19_06_45_0.mcap
C="$here/scripts"
python3 "$C/stage_a_log_analysis.py" --data . --out derived
python3 "$C/stage_a_ulog_analysis.py" --logs ulogs --out derived
python3 "$C/gnss_health.py" --logs ulogs --out derived
python3 "$C/bag_analysis.py" --bag bags/rosbag2_2026_08_26-18_49_01_0.mcap --tag bag1849 --out derived \
  --segments 360:384,642:669.5 --windows hold_641_658:641:658,pilot_658_669.5:658:669.5,final_period_641_669.5:641:669.5 \
  --final 641:669.5 --fig 639:671
python3 "$C/bag_analysis.py" --bag bags/rosbag2_2026_08_26-19_06_45_0.mcap --tag bag1906 --out derived \
  --windows pilot_146_222:146:222,offboard_222_243.5:222:243.5,after_failsafe_243.5_249:243.5:249 \
  --final 187:248.4 --fig 216:251 --ymax 1.0
python3 "$C/sensitivity_analysis.py" --bags bags --out derived
python3 "$C/make_figures.py" --sim . --logs ulogs --res derived --out figures
echo "Done: results in work/derived, figures in work/figures"
