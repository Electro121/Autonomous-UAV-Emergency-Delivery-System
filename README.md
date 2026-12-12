# Rapid-Response Autonomous Emergency Supply Delivery UAV

### A marker-guided autonomous hexacopter for precision landing and emergency supply delivery in Bangladesh.

<p align="center">
  <img src="figures/report/fig5-1_hardware_hexacopter.png" alt="Autonomous emergency delivery hexacopter" width="520">
</p>

<p align="center">
  <b>PX4 · ROS 2 · Raspberry Pi 5 · OpenCV · ArUco · Gazebo</b>
</p>

## Overview

In disaster-affected areas, reaching people with essential supplies can be difficult. Flooded roads, isolated communities, and limited transportation can delay the delivery of medicines, first-aid equipment, and other emergency necessities.

This project explores a practical approach to that problem: an autonomous UAV capable of navigating to a designated location, identifying a landing marker using computer vision, and positioning itself for precision landing and payload delivery.

The system is built around a custom hexacopter, a Pixhawk 6C flight controller, and a Raspberry Pi 5 running ROS 2. An onboard camera detects an ArUco marker placed at the target location, while a vision-based controller continuously adjusts the aircraft's position during descent.

The project progressed from simulation and system design to hardware assembly, software development, and real-world flight testing.

This repository brings together the complete collection of available project materials, including onboard software, simulation experiments, flight recordings, analysis tools, technical figures, and documentation.

---

## Demonstrations

### Real-World Flight Demonstration

The physical hexacopter in action, demonstrating autonomous flight, onboard marker detection, precision positioning, and the emergency delivery concept.

<p align="center">
  <a href="https://www.youtube.com/watch?v=2NkyTLXFUvY">
    <img src="https://img.youtube.com/vi/2NkyTLXFUvY/maxresdefault.jpg" alt="Real-world hexacopter demonstration" width="720">
  </a>
</p>

<p align="center">
  <a href="https://youtu.be/2NkyTLXFUvY">Watch the Real-World Demonstration</a>
</p>

### Simulation Demonstration

The PX4 SITL and Gazebo simulation demonstrates the marker-detection pipeline, horizontal alignment, and controlled descent toward the landing target.

<p align="center">
  <a href="https://www.youtube.com/watch?v=0DffBvsbjrU">
    <img src="https://img.youtube.com/vi/0DffBvsbjrU/maxresdefault.jpg" alt="PX4 Gazebo simulation demonstration" width="720">
  </a>
</p>

<p align="center">
  <a href="https://youtu.be/0DffBvsbjrU">Watch the Simulation Demonstration</a>
</p>

---

## Project Goals

The main objective is to develop a low-cost, open-source UAV platform that can support emergency supply delivery in locations where conventional transportation is difficult.

The system focuses on four capabilities:

- **Autonomous navigation:** Following GPS-based waypoints to reach a designated delivery location.
- **Precision positioning:** Detecting an ArUco marker and correcting the aircraft's horizontal position using onboard computer vision.
- **Payload delivery:** Using a servo-actuated mechanism to release supplies at the designated location.
- **Return to home:** Supporting return-to-launch operations through PX4 and its failsafe mechanisms.

Two aircraft configurations were initially investigated: a multirotor and a fixed-wing hybrid VTOL. Their performance was compared in simulation, and the multirotor configuration was selected for physical implementation.

The final platform is a custom-built hexacopter.

## How the System Works

The delivery process combines GPS navigation with vision-based positioning.

1. A delivery location is selected and the flight route is planned.
2. PX4 handles autonomous waypoint navigation and flight control.
3. Near the target, the onboard camera searches for an ArUco landing marker.
4. The Raspberry Pi processes the camera feed and estimates the marker's relative position.
5. ROS 2 communicates with PX4 to correct the aircraft's position.
6. The aircraft gradually descends when the horizontal alignment is within the specified tolerance.
7. At the designated delivery height, the payload-release mechanism can be activated.
8. The aircraft can return to its launch location using PX4 RTL.

<p align="center">
  <img src="figures/report/fig1-1_system_workflow.png" alt="System workflow" width="750">
</p>

### Hardware Architecture

The aircraft is built around three primary control and computing components.

| Component | Function |
|---|---|
| Pixhawk 6C | Flight control and PX4 autopilot |
| Raspberry Pi 5 | ROS 2 processing and computer vision |
| ESP32 | Payload-release servo control |

The Raspberry Pi communicates with the Pixhawk through UART using uXRCE-DDS. A downward-facing Raspberry Pi Camera Module 3 provides the images required for marker detection.

The payload mechanism uses an ESP32 connected to an MG996R servo.

<p align="center">
  <img src="figures/report/fig1-2_system_architecture.png" alt="Hardware and software system architecture" width="750">
</p>

### Software Architecture

The onboard vision pipeline runs on the Raspberry Pi.

```text
                 Raspberry Pi Camera 3
                          |
                          v
                    Camera Driver
                          |
                          v
                /camera/image_raw
                          |
                          v
                  aruco_detector.py
                          |
                          v
                    /aruco/pose
                          |
                          v
                  Landing Controller
                          |
                          v
                         PX4
                          |
                          v
                     Pixhawk 6C


                  Payload Release
                          |
                          v
                   ESP32 + MG996R
```

The marker detector estimates the marker's position relative to the camera. The landing controller transforms this information into the appropriate coordinate frame and generates position setpoints for PX4.

The controller incorporates proportional position correction, bounded movement steps, controlled descent, and marker-loss recovery.

---

## Hardware Specifications

The hexacopter was assembled using commercially available components.

| Component | Specification |
|---|---|
| Frame | Carbon-fibre hexacopter |
| Flight Controller | Pixhawk 6C |
| Companion Computer | Raspberry Pi 5 |
| Camera | Raspberry Pi Camera Module 3 |
| Motors | 6 × BCUBE 3508, 380 KV |
| ESCs | 6 × 40 A |
| Propellers | 12-inch |
| Battery | 6S 10,000 mAh LiPo |
| Payload Release | ESP32 + MG996R servo |
| Landing Marker | ArUco DICT_4X4_50, 50 × 50 cm |

**Total hardware cost: 97,800 BDT**

For the component breakdown, estimated weight, power budget, and additional details, see [`hardware/README.md`](hardware/README.md).

## Technologies and Tools

| Technology | Application |
|---|---|
| PX4 Autopilot | Flight control and navigation |
| ROS 2 Jazzy | Robotics middleware |
| Python / rclpy | ROS 2 node development |
| OpenCV ArUco | Marker detection and pose estimation |
| Raspberry Pi 5 | Companion computing |
| uXRCE-DDS | PX4–ROS 2 communication |
| Gazebo | Simulation |
| QGroundControl | Mission planning and flight monitoring |
| Python, NumPy, Pandas | Data processing |
| Matplotlib | Analysis and visualization |
| MIT App Inventor | SOS request application |

---

## Repository Structure

The repository is organised into separate sections for onboard software, simulation, flight data, analysis, and documentation.

```text
.
├── README.md
│
├── ros2_ws/
│   └── src/hexctl/
│       └── scripts/              # Onboard ROS 2 nodes
│
├── simulation/
│   ├── ros2_nodes_base/          # Simulation-related nodes
│   └── runs/                     # PX4 SITL experiment data
│
├── data/
│   ├── ulogs/                    # PX4 flight logs
│   ├── bags/                     # ROS 2 MCAP recordings
│   ├── flightA_csv_exports/      # CSV flight-data exports
│   └── derived/                  # Processed analysis results
│
├── analysis/
│   ├── scripts/                  # Analysis scripts
│   ├── reproduce.sh              # Reproduce results and figures
│   └── requirements.txt
│
├── figures/
│   ├── report/                   # Technical figures
│   ├── paper/                    # Research article figures
│   └── src/                      # Figure-generation sources
│
├── hardware/
│   └── README.md                 # Hardware documentation
│
├── media/
│   └── README.md                 # Demonstration media
│
└── docs/
    ├── report/
    │   └── FYDP_Final_Report_Draft.pdf
    ├── KNOWN_ISSUES.md
    ├── UPLOADING.md
    └── zenodo/
```

---

## Installation and Setup

The following instructions describe the intended setup for the companion computer and ROS 2 workspace.

**Note:** These instructions are based on the project's dependencies and configuration. The onboard ROS 2 installation procedure has not been independently retested as part of preparing this repository.

### Requirements

**Companion computer**
- Raspberry Pi 5
- Ubuntu 24.04
- ROS 2 Jazzy
- Micro XRCE-DDS Agent
- Raspberry Pi Camera Module 3

**Flight controller**
- Pixhawk 6C
- PX4 Autopilot v1.17.0
- Compatible `px4_msgs` version

**Development environment**
- Ubuntu 24.04
- ROS 2 Jazzy
- PX4 SITL
- Gazebo
- QGroundControl

### Install Dependencies

```bash
sudo apt update

sudo apt install \
    python3-opencv \
    python3-numpy \
    ros-jazzy-cv-bridge \
    ros-jazzy-sensor-msgs \
    ros-jazzy-geometry-msgs
```

### Clone the Repository

```bash
git clone https://github.com/Electro121/Autonomous-UAV-Emergency-Delivery-System.git

cd Autonomous-UAV-Emergency-Delivery-System
```

### Prepare the ROS 2 Workspace

```bash
cd ros2_ws/src

git clone https://github.com/PX4/px4_msgs.git
```

Check out the `px4_msgs` release compatible with PX4 v1.17.

Build the workspace:

```bash
cd ..

colcon build

source install/setup.bash
```

### Configure PX4–ROS 2 Communication

Build and configure the Micro XRCE-DDS Agent according to the Pixhawk UART connection.

Example:

```bash
MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600
```

The serial device and baud rate must match the actual hardware configuration and PX4 settings.

A compatible camera driver is also required. It must publish:

```text
/camera/image_raw
/camera/camera_info
```

The camera driver and calibration procedure are not included in this repository.

---

## Running the ROS 2 Nodes

The ROS 2 package contains independent nodes for camera processing, marker detection, flight control, and battery monitoring.

Each node can be started in a separate terminal after sourcing the workspace.

```bash
source install/setup.bash
```

| Node | Description |
|---|---|
| `aruco_detector.py` | Detects ArUco markers and estimates their position. |
| `aruco_compressed.py` | Compresses debug images for transmission to the ground station. |
| `battery_monitor.py` | Monitors battery information received from PX4. |
| `takeoff_hold.py` | Arms, takes off, and holds at a specified altitude. |
| `takeoff_hold_fix.py` | Adds feedback-validity checks and abort handling. |
| `aruco_landing.py` | Performs marker-based positioning and controlled descent. |
| `aruco_land_hold.py` | Aligns over the marker and holds approximately 2 m above it. |
| `hold_release.py` | Aligns over the marker and triggers payload release. |

Example:

```bash
ros2 run hexctl aruco_detector.py
```

In another terminal:

```bash
ros2 run hexctl hold_release.py
```

For additional implementation details, limitations, and known issues, see [`docs/KNOWN_ISSUES.md`](docs/KNOWN_ISSUES.md).

> **Safety:** Some nodes automatically arm the aircraft and switch it into OFFBOARD mode. Test with propellers removed before attempting any flight. Real-world testing requires an experienced RC pilot ready to take over, an appropriate test environment, and compliance with applicable aviation regulations.

---

## Simulation and Testing

The system was evaluated using PX4 Software-in-the-Loop (SITL), Gazebo, and ROS 2 before physical flight testing.

Four simulation scenarios were investigated:

1. Marker landing under normal camera conditions.
2. Marker landing with simulated camera noise.
3. Hovering under zero-wind conditions.
4. Hovering under simulated wind conditions of 15 m/s.

The experiments also compared multirotor and fixed-wing hybrid VTOL configurations.

The simulated multirotor used PX4's `x500_mono_cam_down` model.

<p align="center">
  <img src="figures/report/sim_gazebo_multirotor_marker.png" alt="Gazebo simulation of marker-guided landing" width="750">
</p>

The simulation workspace, experiment details, and available run files can be found in [`simulation/README.md`](simulation/README.md).

**Note:** The custom Gazebo world used during development is not included in the repository.

---

## Results

The system was evaluated through simulation experiments and real-world flight tests. The results demonstrate the capabilities of the platform while also highlighting areas that require further development.

### Simulation Performance

The following table presents the roll and pitch RMS values reported during the simulation experiments.

| Scenario | Multirotor | VTOL |
|---|---:|---:|
| Marker landing, no noise | 0.99° / 1.15° | 3.79° / 1.37° |
| Marker landing, camera noise | 0.84° / 1.08° | Failed to land |
| Hover, 0 m/s wind | 0.135° / 0.51° | 0.98° / 0.29° |
| Hover, 15 m/s wind | 1.99° / 8.15° | 3.59° / 3.15° |

The multirotor demonstrated better overall performance in the landing and hover experiments. It was also the only configuration that successfully completed the simulated marker landing under the tested camera-noise conditions.

These findings supported the selection of the multirotor configuration for physical implementation.

<p align="center">
  <img src="figures/report/fig4-1_normalised_performance_heatmap.png" width="49%" alt="Simulation performance heatmap">
  <img src="figures/report/fig4-2_rms_error_comparison.png" width="49%" alt="RMS error comparison">
</p>

### Real-World Flight Performance

During physical testing, the hexacopter demonstrated autonomous marker tracking and horizontal positioning during descent.

The observed horizontal centring offsets were approximately **0.13–0.37 m**.

Several challenges were also identified:

- Intermittent marker detection loss.
- Oscillation around the landing marker.
- Altitude-estimation drift.
- A telemetry dropout during field testing.

These observations provided useful insight into the differences between simulated and real-world flight performance.

<p align="center">
  <img src="figures/report/fig5-4_marker_centering_final_descent.png" width="49%" alt="Marker centring during descent">
  <img src="figures/report/fig4-5_lateral_offset_final_descent.png" width="40%" alt="Lateral positioning error">
</p>

### Payload and Flight Performance

Additional experiments investigated the relationship between payload weight, flight time, power consumption, and operating range.

<p align="center">
  <img src="figures/report/fig4-3_payload_vs_flight_time_power.png" width="49%" alt="Payload versus flight time and power consumption">
  <img src="figures/report/fig4-4_payload_vs_range.png" width="49%" alt="Payload versus operating range">
</p>

### Requirement Evaluation

| Capability | Status |
|---|---|
| Autonomous waypoint navigation | Achieved |
| Onboard marker detection | Achieved with limitations |
| Marker-based precision positioning | Demonstrated |
| Payload delivery mechanism | Achieved |
| 15–30 minute endurance with return reserve | Partially validated |
| Telemetry | Partially achieved |
| Altitude control | Requires improvement |
| Environmental robustness | Partially validated through simulation |

---

## Flight Data and Analysis

An important part of the project was preserving flight data and making the analysis reproducible.

The repository includes the original PX4 flight logs, ROS 2 recordings, exported datasets, and Python scripts used to investigate system performance.

Available data includes:

- 12 PX4 ULog files.
- 2 ROS 2 MCAP recordings from marker flights A and B.
- CSV exports used in the technical report.
- Processed analysis results.
- Scripts for generating plots and reproducing results.

The analysis pipeline runs independently of ROS 2 using Python and common scientific libraries.

To reproduce the analysis:

```bash
pip install -r analysis/requirements.txt

bash analysis/reproduce.sh
```

The analysis was reproduced on 12 December 2026. Nine of the ten generated files were byte-identical to the existing results. The remaining file differed only because of floating-point rounding.

Additional details are available in [`docs/KNOWN_ISSUES.md`](docs/KNOWN_ISSUES.md).

### Related Research

The flight-data analysis also forms the basis of a research article:

*From Simulation to Field: A Log-Based Failure Analysis of a Low-Cost Marker-Guided Landing Hexacopter Developed for Emergency Delivery.*

**Journal:** Drones

**Status:** Submitted

The associated research figures are available in [`figures/paper/`](figures/paper/).

---

## Limitations and Future Development

The project demonstrates the feasibility of combining GPS navigation and onboard computer vision for marker-guided UAV positioning. However, the current implementation still has limitations that need to be addressed before it can be considered suitable for operational disaster-response missions.

### Current Limitations

- Marker detection can become unreliable under changing lighting conditions, vibration, and partial occlusion.
- The landing controller sometimes oscillates around the marker instead of converging smoothly.
- Altitude estimation can drift during flight.
- Telemetry reliability requires improvement.
- Performance under strong wind needs further investigation.
- Extensive testing in realistic disaster environments has not yet been completed.

Some development artefacts are also unavailable in this repository:

- Original payload-release script and ESP32 firmware.
- Custom Gazebo world.
- Some original project photographs.
- Confirmed copies of every exact software version used during physical flights.

### Future Improvements

Potential directions for further development include:

1. **Improved computer vision:** More reliable marker detection under low light, shadows, and partial occlusion.
2. **Better landing control:** Reduced oscillation and improved positioning accuracy through improved control algorithms and state estimation.
3. **Obstacle avoidance:** Integration of LiDAR, rangefinders, or stereo cameras.
4. **Improved endurance:** Optimisation of the propulsion system, aircraft weight, and battery technology.
5. **Reliable communication:** Improved telemetry coverage and redundant communication links.
6. **Extended field testing:** More extensive validation under different weather and environmental conditions.

---

## Acknowledgements

This project builds upon several excellent open-source technologies and research contributions.

Special thanks to the communities and developers behind:

- [PX4 Autopilot](https://px4.io/)
- [ROS 2](https://docs.ros.org/)
- [Gazebo](https://gazebosim.org/)
- [OpenCV](https://opencv.org/)

The ArUco marker implementation is based on the work of Garrido-Jurado et al., published in *Pattern Recognition*, 47(6), 2014.

The analysis scripts were developed with assistance from a generative AI tool and subsequently checked against the original flight logs.

---

## License

The repository currently does not include a `LICENSE` file.

The original project deposit suggests:

- **MIT License** for source code.
- **CC BY 4.0** for datasets and figures.

Until the appropriate licence files are added, the repository contents remain subject to default copyright.

If you use the datasets or build upon this work, please cite the associated research article and Zenodo deposit once their publication details and DOIs become available.

---

<p align="center">
  <b>From simulation to a real flying hexacopter.</b>
  <br>
  <i>Built to explore how autonomous aerial systems can support emergency response.</i>
</p>
