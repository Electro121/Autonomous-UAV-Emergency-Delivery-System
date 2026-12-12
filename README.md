# Rapid-Response Autonomous Emergency Supply Delivery UAV
### Marker-guided precision landing hexacopter (PX4 + ROS 2 + ArUco) for last-mile relief delivery in Bangladesh

Final Year Design Project (FYDP: EEE499P / EEE499D / EEE499C)

<p align="center">
  <img src="figures/report/fig5-1_hardware_hexacopter.png" alt="Hexacopter on the ArUco landing marker" width="520">
</p>

This repository contains the onboard ROS 2 software, simulation nodes and recorded runs, field flight
logs, a reproducible log-analysis pipeline, figures and the project report of a low-cost hexacopter. The
hexacopter flies to a relief point by GPS, finds a ground ArUco marker with an onboard camera, centres over
it while descending, and releases a payload.

---

## Contents
1. [Overview and objectives](#1-overview-and-objectives)
2. [Problem statement and motivation](#2-problem-statement-and-motivation)
3. [System architecture](#3-system-architecture)
4. [Hardware and software requirements](#4-hardware-and-software-requirements)
5. [Technologies used](#5-technologies-used)
6. [Repository structure](#6-repository-structure)
7. [Installation and setup](#7-installation-and-setup)
8. [Simulation](#8-simulation)
9. [Workflow and implementation](#9-workflow-and-implementation)
10. [Key features](#10-key-features)
11. [Results and figures](#11-results-and-figures)
12. [Demonstration videos](#12-demonstration-videos)
13. [Limitations and future work](#13-limitations-and-future-work)
14. [Credits and acknowledgements](#14-credits-and-acknowledgements)
15. [Licence](#15-licence)

---

## 1. Overview and objectives

The project designs and validates an autonomous UAV that delivers emergency supplies (medicines, first
aid, small relief kits) to communities cut off by floods or other disasters. The objectives, from the
report (§1.2.1):

1. **Autonomous GPS navigation** to a designated relief point using pre-planned waypoints.
2. **Marker-based precision landing**: detect an ArUco marker at the relief point and align with it.
3. **Automated supply deployment** with a servo-actuated release once the vehicle is in position.
4. **Return to base** after delivery, and as a failsafe on low battery or emergency.

Two airframes were designed and compared in simulation: a multirotor and a fixed-wing hybrid VTOL. The
**multirotor** was selected and built as a **hexacopter**, then tested in real flights.

## 2. Problem statement and motivation

In Bangladesh's low-lying delta, monsoon floods regularly cut roads and isolate rural communities, chars
and hilly areas. The 2024 monsoon floods affected an estimated 5.8 million people (report ref. [3]).
Boats, road vehicles and occasional helicopters are slow or unavailable in the first critical hours.
Commercial drone-delivery systems such as Zipline or Matternet depend on expensive proprietary
infrastructure. Plain GPS waypoint landing is not accurate enough to set down in small, unprepared clearings.

The project therefore targets a **low-cost, open-source (PX4/ROS 2), COTS-based** platform that can land
on a **portable marker placed by responders**, within Bangladesh's CAAB drone rules (VLOS, ≤120 m AGL).

## 3. System architecture

**System workflow.** A help request (SOS app with GPS) reaches the base station. The UAV is dispatched,
takes off, flies to the target, searches for the marker, centres and descends, releases the payload and
returns home.

![System workflow](figures/report/fig1-1_system_workflow.png)

**Power and control architecture.** A 6S 10 000 mAh LiPo feeds a PDB, six 40 A ESCs and six 380 KV
motors. A Pixhawk 6C runs PX4. A Raspberry Pi 5 runs ROS 2 and the vision pipeline and talks to the
Pixhawk over UART (uXRCE-DDS). An ESP32 drives the MG996R release servo.

![System architecture](figures/report/fig1-2_system_architecture.png)

**Software architecture.**

```
 Pi Camera 3 ──► camera driver ──► /camera/image_raw, /camera/camera_info
                                          │
                                          ▼
                              aruco_detector.py  ──► /aruco/pose  (marker position, camera frame)
                                          │          /aruco/debug_image ─► aruco_compressed.py (small JPEG for the GCS)
                                          ▼
   PX4 (Pixhawk 6C) ◄──uXRCE-DDS──►  hold_release.py / aruco_landing.py   (offboard position control)
     /fmu/out/vehicle_local_position_v1, vehicle_attitude, vehicle_status_v1
     /fmu/in/offboard_control_mode, trajectory_setpoint, vehicle_command
                                          │
                                          ▼
                              servo_release.py (serial) ──► ESP32 ──► MG996R servo   [script not included]
```

The full control math (pinhole projection, frame transformations, P-controller, clamping, stepped
descent and marker-loss recovery) is in the report, §2.4.2, and in the landing flowchart:
[`figures/report/fig2-3_landing_control_flowchart.png`](figures/report/fig2-3_landing_control_flowchart.png).

## 4. Hardware and software requirements

**Hardware** (details and costs in [`hardware/README.md`](hardware/README.md)):

| Component | Used in this project |
|-----------|----------------------|
| Frame | Carbon-fibre hexacopter (PX4 "Generic Hexarotor x") |
| Flight controller | Pixhawk 6C |
| Companion computer | Raspberry Pi 5 |
| Camera | Raspberry Pi Camera Module 3, facing down |
| Propulsion | 6 × BCUBE 3508 380 KV, 6 × 40 A ESC, 12" props |
| Battery | 6S 10 000 mAh LiPo |
| Payload release | ESP32 + MG996R servo |
| Marker | ArUco `DICT_4X4_50`, 50 cm × 50 cm |

Total hardware cost: **97,800 BDT** (report, Table 8.1).

**Software**

| Item | Version / note |
|------|----------------|
| OS (companion) | Ubuntu 24.04 (inferred from the Python 3.12 / CMake 3.28 build artefacts) |
| ROS 2 | Jazzy (inferred, and referenced in the report) |
| PX4 Autopilot | v1.17.0 (from the ULogs) |
| `px4_msgs` | Matching PX4 v1.17 (topics with `_v1` suffix) |
| Micro XRCE-DDS Agent | PX4 ↔ ROS 2 bridge |
| OpenCV | **≤ 4.6** with the `aruco` module (legacy ArUco API, see [Known issues](docs/KNOWN_ISSUES.md)) |
| Python packages | `numpy`, `cv_bridge` |
| Ground control | QGroundControl |
| Simulation | PX4 SITL + Gazebo (gz), `ros_gz_bridge` |
| Analysis | Python 3 with `numpy`, `pandas`, `matplotlib` (no ROS) |

## 5. Technologies used

PX4 Autopilot · ROS 2 (rclpy) · uXRCE-DDS · MAVLink · OpenCV ArUco · Gazebo · QGroundControl ·
Python · MIT App Inventor (SOS request app) · Graphviz / Matplotlib (figures)

## 6. Repository structure

```
.
├── README.md                     ← this file
├── ros2_ws/src/hexctl/           ROS 2 package flown on the hexacopter (Raspberry Pi)
│   ├── CMakeLists.txt, package.xml
│   └── scripts/                  detector, landing / hold / release controllers, take-off, battery monitor
├── simulation/
│   ├── ros2_nodes_base/          simulation-era nodes (lifecycle versions + noise generator)
│   └── runs/                     7 PX4 SITL + Gazebo runs (CSV)
├── data/
│   ├── ulogs/                    12 PX4 ULog files (8 Aug 2026)
│   ├── bags/                     2 ROS 2 MCAP bags of marker flights A and B
│   ├── flightA_csv_exports/      CSV exports used in the report
│   └── derived/                  analysis results (JSON/CSV)
├── analysis/
│   ├── scripts/                  ULog/MCAP readers and analysis scripts (no ROS needed)
│   ├── reproduce.sh              re-runs every analysis and figure
│   └── requirements.txt
├── figures/
│   ├── report/                   figures taken from the project report
│   ├── paper/                    article figures 1–11 + S1 (600 dpi)
│   └── src/                      Graphviz sources and figure-composition script
├── hardware/README.md            components, architecture, weight/power budget, BOM
├── media/README.md               demonstration video links
└── docs/
    ├── report/FYDP_Final_Report_Draft.pdf
    ├── KNOWN_ISSUES.md           code/data issues found while organising (read this)
    ├── UPLOADING.md              how to push this repo (file-size notes)
    └── zenodo/                   original Zenodo deposit README and metadata
```

## 7. Installation and setup

> These instructions follow from the code and its dependencies. The ROS 2 nodes were **not** run or
> tested while preparing this repository; only the analysis pipeline was run (see §11).

### 7.1 Companion computer (Raspberry Pi 5, Ubuntu 24.04 + ROS 2 Jazzy)

```bash
# ROS 2 Jazzy installed per docs.ros.org; then:
sudo apt install python3-opencv python3-numpy ros-jazzy-cv-bridge ros-jazzy-sensor-msgs ros-jazzy-geometry-msgs

# Workspace with px4_msgs (branch matching your PX4 version) and this package
git clone <this-repo> && cd <this-repo>/ros2_ws/src
git clone https://github.com/PX4/px4_msgs.git      # check out the release matching PX4 v1.17
cd .. && colcon build
source install/setup.bash
```

Micro XRCE-DDS Agent (build from <https://github.com/eProsima/Micro-XRCE-DDS-Agent>), then start it on
the UART connected to the Pixhawk. The device and baud rate depend on your wiring and on PX4's
`UXRCE_DDS_CFG` / serial settings:

```bash
MicroXRCEAgent serial --dev /dev/<your-uart> -b <baud>
```

You also need a camera driver that publishes `/camera/image_raw` and `/camera/camera_info` (with a valid
calibration). It is not part of this repository.

### 7.2 Running the onboard nodes

The package has no launch files. Start each node in its own terminal (after `source install/setup.bash`):

```bash
ros2 run hexctl aruco_detector.py      # marker detection -> /aruco/pose
ros2 run hexctl aruco_compressed.py    # optional: tiny JPEG debug stream for the ground station
ros2 run hexctl battery_monitor.py     # optional: prints battery voltage/current
ros2 run hexctl hold_release.py        # arm, OFFBOARD, centre over marker, hold 2 m above it, release payload
```

| Node | What it does |
|------|--------------|
| `aruco_detector.py` | Detects `DICT_4X4_50` markers, estimates the 0.5 m marker pose, needs 3 consecutive frames before publishing, rejects implausible distances |
| `aruco_compressed.py` | Downscales `/aruco/debug_image` to 160×120 JPEG at 5 Hz |
| `takeoff_hold.py` / `takeoff_hold_fix.py` | Arm, OFFBOARD, climb to 5 m and hold. The `_fix` version adds feedback-validity checks and aborts |
| `aruco_landing.py` | P-controller (kp 0.7, step ≤ 0.8 m) centring. It descends 0.5 m per tick when within 0.15 m, down to landing |
| `aruco_land_hold.py` | Same centring, but stops and holds 2 m above the marker. Uses time-boxed last-known-marker recovery |
| `hold_release.py` | `aruco_land_hold.py` plus a one-time payload release via `servo_release.py` |
| `battery_monitor.py` | Logs `/fmu/out/battery_status` |

⚠️ **Safety:** these nodes arm the vehicle and switch it to OFFBOARD automatically. Test with propellers
removed first, keep an RC pilot ready to take over, and fly only within CAAB rules.

### 7.3 Analysis (any computer, no ROS)

```bash
pip install -r analysis/requirements.txt
bash analysis/reproduce.sh
```

## 8. Simulation

Platforms were compared in **PX4 SITL + Gazebo + ROS 2** in four scenarios: marker landing without noise,
marker landing with camera noise (Gaussian, salt-and-pepper, motion blur, JPEG artefacts), hover in
0 m/s wind, and 15 m/s wind. The simulated multirotor was PX4's `x500_mono_cam_down` quadcopter. Setup,
node list, run files and the general launch sequence are in **[`simulation/README.md`](simulation/README.md)**.
The custom Gazebo world was not part of the uploaded files.

![Gazebo simulation](figures/report/sim_gazebo_multirotor_marker.png)

## 9. Workflow and implementation

1. **Mission planning and take-off.** In the design, waypoints are planned in QGroundControl and flown by
   PX4. The ROS 2 nodes in this repository do **not** follow waypoints themselves. They wait for valid PX4
   position and attitude, record home, arm, switch to OFFBOARD and climb to 5 m above home.
2. **Search.** Until a marker is seen, the node holds above home. In the field tests the marker was
   placed near the take-off point.
3. **Detection.** `aruco_detector.py` publishes the marker position in the camera optical frame.
4. **Frame transformation.** The landing node rotates the detection optical → body (NED) with a 0.1 m
   camera offset, then body → world with the vehicle attitude quaternion. This gives the marker's world position.
5. **Centring.** A proportional step `u = kp·e` (kp = 0.7, clamped to 0.8 m) moves the position setpoint
   toward the marker.
6. **Descent.** The vehicle descends only when the horizontal error is < 0.15 m, in 0.5 m steps. Otherwise
   it holds height and keeps centring.
7. **Marker loss.** If the marker is lost (> 0.5 s), the node steers to the last known position for up to
   2 s. After that it holds its current position rather than descending blind.
8. **Delivery.** At 2 m above the marker, `hold_release.py` holds and triggers the servo release once.
   `aruco_landing.py` instead continues down to landing.
9. **Return.** The nodes do not command return-to-base. It is left to PX4's RTL mode and failsafes
   (triggered by the pilot, the ground station or a failsafe condition).

## 10. Key features

- Fully onboard vision on a Raspberry Pi 5. No ground-side image processing.
- Robust detection gating: consecutive-frame confirmation and distance plausibility checks.
- Safety guards in the newer nodes: no arming until PX4 feedback is valid, non-finite setpoints blocked,
  OFFBOARD-exit warnings, time-boxed marker-loss recovery.
- Non-blocking payload release in a background thread, so setpoint streaming never stalls.
- Bandwidth-light debug video for the ground station.
- Camera-noise injection for robustness testing in simulation.
- Fully reproducible log analysis from raw PX4 ULogs and ROS 2 bags, with no ROS installation needed.

## 11. Results and figures

### Simulation: multirotor vs VTOL (report, Table 4.1, RMS values)

| Scenario | Metric | Multirotor | VTOL |
|----------|--------|-----------:|-----:|
| Marker landing, no noise | Roll / Pitch RMS (°) | 0.99 / 1.15 | 3.79 / 1.37 |
| Marker landing, camera noise | Roll / Pitch RMS (°) | 0.84 / 1.08 | **failed to land** |
| Hover, 0 m/s | Roll / Pitch RMS (°) | 0.135 / 0.51 | 0.98 / 0.29 |
| Wind, 15 m/s | Roll / Pitch RMS (°) | 1.99 / 8.15 | 3.59 / 3.15 |

<p>
<img src="figures/report/fig4-1_normalised_performance_heatmap.png" width="49%">
<img src="figures/report/fig4-2_rms_error_comparison.png" width="49%">
</p>

The multirotor was more stable in landing and hover, and it was the only platform that landed with camera
noise. It was selected and built as a hexacopter for extra thrust margin and fault tolerance (report §4.3).

### Real flight (report, Chapter 5)

- Autonomous marker tracking and centring during descent, with horizontal offsets of about **0.13–0.37 m**.
- Problems observed: intermittent marker tracking loss, altitude-estimate drift, and a telemetry failure.

<p>
<img src="figures/report/fig5-4_marker_centering_final_descent.png" width="49%">
<img src="figures/report/fig4-5_lateral_offset_final_descent.png" width="40%">
</p>

### Payload trade-off (report, Figures 4.3–4.4)

<p>
<img src="figures/report/fig4-3_payload_vs_flight_time_power.png" width="49%">
<img src="figures/report/fig4-4_payload_vs_range.png" width="49%">
</p>

### Requirement evaluation (report, Table 5.1)

| Requirement | Status |
|-------------|--------|
| Autonomous waypoint navigation | Achieved |
| Onboard marker detection | Achieved with limitations |
| Precision landing (≈0.13–0.37 m centring) | Demonstrated |
| Payload capability | Achieved |
| Flight endurance (15–30 min with RTB reserve) | Partially validated |
| Telemetry | Partially achieved |
| Altitude control | Requires improvement |
| Environmental robustness | Partially achieved (simulation) |

### Log-based failure analysis

`data/` and `analysis/` hold the material for the article *From Simulation to Field: A Log-Based Failure
Analysis of a Low-Cost Marker-Guided Landing Hexacopter Developed for Emergency Delivery* (submitted to
*Drones*). Running `analysis/reproduce.sh` on 12 Dec 2026 regenerated `data/derived/`: 9 of 10 files were
byte-identical, and the tenth differed only by floating-point rounding (details in
[`docs/KNOWN_ISSUES.md`](docs/KNOWN_ISSUES.md)). The article figures are in [`figures/paper/`](figures/paper/).

### More figures
All report figures are in [`figures/report/`](figures/report/): design-approach workflows, ROS 2
simulation architecture, SOS app, PX4 flight review, GPS trajectory, pitch, failsafe flags, altitude.

## 12. Demonstration videos

### Simulation demonstration
PX4 SITL + Gazebo run of the marker-guided landing pipeline: detection, centring and stepped descent
onto the ArUco marker.

[![Simulation demonstration](https://img.youtube.com/vi/0DffBvsbjrU/hqdefault.jpg)](https://youtu.be/0DffBvsbjrU)

▶️ https://youtu.be/0DffBvsbjrU

### Final project demonstration
Real-flight demonstration of the hexacopter: autonomous flight, marker detection, precision descent and
payload delivery.

▶️ **[PLACEHOLDER: add the final demonstration YouTube link here]**

<!-- When the link is ready, replace the placeholder line above with:
[![Final project demonstration](https://img.youtube.com/vi/VIDEO_ID/hqdefault.jpg)](https://youtu.be/VIDEO_ID)
-->

## 13. Limitations and future work

**Current limitations** (report, Chapters 4, 5 and 10, and [`docs/KNOWN_ISSUES.md`](docs/KNOWN_ISSUES.md)):
- Intermittent marker tracking in real lighting and vibration. The landing controller oscillates around
  the marker instead of converging fully.
- Altitude-estimate drift, and a telemetry dropout during field tests.
- Stability drops in strong wind (15 m/s simulation: pitch RMS ≈ 8°).
- Not yet ready for unrestricted deployment in uncontrolled disaster scenarios.
- Repository gaps: the payload-release script and ESP32 firmware, the Gazebo world and the original
  photos for Figure 1 are not included. The exact flown node versions could not be confirmed.

**Future work** (report §10.2):
- Better marker detection in low light, shadows and partial occlusion: active illumination, IR-reflective
  markers with an IR camera, a lightweight fallback detector.
- Obstacle detection and avoidance (rangefinder, LiDAR or stereo) with reactive local avoidance.
- Longer endurance and range: battery technology, weight and propulsion efficiency, relay or secondary
  ground station, battery-swap station.

## 14. Credits and acknowledgements

- **Team:** `[PLACEHOLDER: team member names and student IDs]`
- **Supervisor:** `[PLACEHOLDER]`
- **Institution / department:** `[PLACEHOLDER]`
- Built on open-source work by the [PX4](https://px4.io), [ROS 2](https://docs.ros.org),
  [Gazebo](https://gazebosim.org) and [OpenCV](https://opencv.org) communities. ArUco markers:
  Garrido-Jurado et al., *Pattern Recognition* 47(6), 2014.
- The analysis scripts in `analysis/` were written with help from a generative AI tool and checked by the
  authors against the raw logs (per the Zenodo deposit README).

## 15. Licence

`[PLACEHOLDER: choose a licence]`. The Zenodo deposit suggests **MIT** for code and **CC BY 4.0** for data
and figures. Until a `LICENSE` file is added, default copyright applies.

If you use the data, please cite the article and Zenodo deposit (DOIs to be added after publication).
