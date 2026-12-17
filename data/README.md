# Flight data

Field and derived data from the Zenodo deposit that accompanies the article *From Simulation to Field:
A Log-Based Failure Analysis of a Low-Cost Marker-Guided Landing Hexacopter Developed for Emergency
Delivery* (submitted to *Drones*). The deposit's own description is kept in
`docs/zenodo/README_zenodo_deposit.md`.

| Folder | Contents | Size |
|--------|----------|------|
| `ulogs/` | 12 PX4 v1.17.0 ULog files, 8 Aug 2026 (logs 50–61, Pixhawk 6C, hexarotor x). Four of them are arm checks without take-off. | ~19 MB |
| `bags/` | ROS 2 bags (MCAP, uncompressed) of the two marker flights, A and B. Topics: `/aruco/pose`, `/camera/camera_info`, `/fmu/out/vehicle_attitude`, `/fmu/out/vehicle_local_position_v1`, `/fmu/out/vehicle_odometry`, `/fmu/out/vehicle_status_v1`, `/fmu/out/vehicle_control_mode`. No images were recorded. | 40 MB + 16 MB |
| `flightA_csv_exports/` | CSV exports of flight A's marker pose and altitude, made for the project report | <1 MB |
| `derived/` | Every result file produced by `analysis/reproduce.sh` (JSON/CSV) | <0.1 MB |

The simulation runs are in `simulation/runs/`.

**Dates:** the Raspberry Pi clock stamps the bags 26 Aug 2026. The project records give 28 Aug 2026, and
the Pi clock could not be verified.

**Frames and units:** times are seconds since the start of each log. Heights are EKF2 local NED (z
positive down) unless stated. In the bags, detection times are the image stamp plus a calibrated offset
(0.9 s for flight A, 1.0 s for flight B).

**Privacy:** the logs contain GNSS coordinates of the university test field.

**Inspecting the logs:** ULogs open in [PX4 Flight Review](https://review.px4.io) or with `pyulog`. MCAP bags
open in Foxglove or with `ros2 bag info`. The repository's analysis scripts read both without ROS.
