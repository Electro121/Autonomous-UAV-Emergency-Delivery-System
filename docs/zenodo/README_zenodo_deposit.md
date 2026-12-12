# Data and code: From Simulation to Field — a log-based failure analysis of a low-cost marker-guided landing hexacopter

This deposit holds every log and script behind the article *From Simulation to Field: A Log-Based
Failure Analysis of a Low-Cost Marker-Guided Landing Hexacopter Developed for Emergency Delivery*
(submitted to *Drones*). Authors: [AUTHOR TO VERIFY]. Article DOI: [to be added after acceptance].

## Contents

| Folder | What it holds |
| --- | --- |
| `data/ulogs/` | 12 PX4 v1.17.0 ULog files from 8 August 2026 (logs 50–61; Pixhawk 6C, hexarotor x). Four are arm checks without take-off. |
| `data/bags/` | ROS 2 bags (MCAP, uncompressed) of the two marker flights, flight A and flight B. The Raspberry Pi clock dates them 26 August 2026 (18:49 and 19:06 local time); the team's records give 28 August, and the clock could not be verified. Topics: `/aruco/pose`, `/camera/camera_info`, `/fmu/out/vehicle_attitude`, `/fmu/out/vehicle_local_position_v1`, `/fmu/out/vehicle_odometry`, `/fmu/out/vehicle_status_v1`, `/fmu/out/vehicle_control_mode`. No images were recorded. |
| `data/flightA_csv_exports/` | CSV exports of flight A's marker poses and altitude made for the original project report; used only to reproduce the report's numbers. |
| `data/simulation/` | Seven PX4 SITL + Gazebo runs (attitude and local position, about 100 Hz): three marker landings, two hovers, two 15 m/s wind take-offs. |
| `data/derived/` | Every result file the article's numbers come from (JSON and CSV), including `gnss_receiver_health.csv` (Table S2) and `sensitivity_results.json` (Tables S3, S4, including the held-out calibration check). |
| `code/analysis/` | Dependency-free readers and the analysis scripts (Python 3, NumPy; Matplotlib for figures). |
| `code/ros2_nodes_base/` | Base (simulation-era) versions of the four ROS 2 nodes. The versions flown in the field were modified and later lost; see the article, Section 2.2. |
| `code/figures_src/` | Graphviz sources for Figures 1c and 2, and the script that composes Figure 1. |
| `figures/` | Figures 1–11 at 600 dpi, and Figure S1 (the team's screen capture of the flown landing node's console during flight A). |

## Reproducing the results

`./reproduce.sh` re-runs every analysis into `work/derived` and regenerates Figures 3–11 into `work/figures`
(Python 3 with NumPy, pandas and Matplotlib; about one minute). On 19 October 2026 its outputs were byte-identical to
the files in `data/derived/`. Figures 1 and 2 are built from `code/figures_src/` with Graphviz and Pillow.

## Notes

- Times are seconds since the start of each log. In the bags, detection times are the image stamp plus the calibrated image-time offset (0.9 s for flight A, 1.0 s for flight B), so they share the bag clock with the PX4 messages; the raw image stamps run 1.013 s behind the bag receive times. Heights are EKF2 local NED (z positive down) unless stated.
- The raw logs contain the GNSS coordinates of the university test field.
- The analysis scripts were written with the help of a generative AI tool (Claude, Anthropic) and checked by the authors against the raw logs.

## Licence

[AUTHOR TO VERIFY — suggested: data and figures under CC BY 4.0; code under the MIT License.]
