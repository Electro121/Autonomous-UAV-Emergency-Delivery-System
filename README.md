# Autonomous UAV Emergency Delivery System

A marker-guided hexacopter for emergency supply delivery, built in Bangladesh in 2026. It flies a GPS waypoint mission to the delivery area, finds
an ArUco marker on the ground with a downward Raspberry Pi Camera Module 3, centres itself over the
marker using onboard computer vision, and releases the payload with a servo mechanism. PX4 on a
Pixhawk 6C does the flight control; ROS 2 Jazzy on a Raspberry Pi 5 does the vision and the
landing logic.

This repository has the onboard ROS 2 code, the simulation runs, the published flight logs, the
scripts that analyse them, and documentation of how the system works and how it performed.

![The hexacopter standing on the ArUco landing marker with the blue payload container under its frame](figures/report/fig5-1_hardware_hexacopter.png)

**Project website:** <https://electro121.github.io/Autonomous-UAV-Emergency-Delivery-System/>
(source: [`index.html`](index.html)).

## Why

In Bangladesh's low-lying delta, floods cut off rural communities every monsoon; the 2024 floods
affected an estimated 5.8 million people (report, §1.1.1). Boats and road convoys are slow when
roads and bridges are gone. A UAV can fly over the water, but GPS alone puts it within a few
metres of the target, which isn't good enough for a small clearing. The idea of this project is to
add a printed marker at the drop point and let the aircraft line itself up on it with a camera,
using low-cost, open-source parts (97,800 BDT of hardware) and staying within Bangladesh's CAAB
limits (below 120 m, within visual line of sight).

## What it achieved

The requirement evaluation, and where the evidence for each item is:

| Capability | Status | Evidence in this repository |
|---|---|---|
| Autonomous GPS waypoint navigation | Achieved | Field-tested. The log of that flight is not among the 12 published ULogs |
| Onboard ArUco marker detection | Achieved, with limitations | Flight logs: 26–30 detections/s; marker lost near the image edge at low height |
| Marker-based precision positioning | Demonstrated | Flight logs: 0.13–0.37 m camera-frame centring offset in flight A's final descent |
| Payload delivery mechanism (ESP32 + MG996R servo) | Achieved | Field-tested: videos of 28 August 2026 |
| Companion-computer control of PX4 (OFFBOARD over uXRCE-DDS) | Achieved | Flight logs: log 53, flights A and B |
| Autonomous landing on the marker | Demonstrated in simulation | SITL: touchdown 0.04–0.10 m from the marker |
| 15–30 min endurance with return reserve | Partly validated | Estimate: 24 min from measured hover power, 29 min design figure |
| Telemetry | Partly achieved | Ground-station link dropped for 47 s in log 53 |
| Altitude control | Needs improvement | GNSS-height drift; a 16 m climb instead of 5 m in log 53 |
| Environmental robustness | Partly validated in simulation | 15 m/s wind and camera-noise SITL runs |

The main limits found in the field were the camera's 38° × 29° field of view at the 640 × 480
detection stream (the marker leaves the image when the aircraft is low and slightly off-centre),
GNSS-based altitude drift, and an altitude rule that alternates between "step down" and "climb
back" around the 0.15 m centring threshold. [Field tests](docs/field-tests.md) and
[lessons and limitations](docs/lessons-and-limitations.md) go through them with data.

## How it works

![System architecture](assets/diagrams/system-architecture.svg)

A delivery has four stages: a PX4 waypoint mission (planned in QGroundControl) takes the aircraft
to the delivery area; the onboard camera finds the marker; the landing controller on the Pi centres
the aircraft over it and steps it down; and at 2 m above the marker the Pi triggers the ESP32 to
release the payload. PX4's return-to-launch mode brings it home.

PX4 does all of the flying: estimation, position control and failsafes. During the marker phase
the Pi only sends position setpoints, ten times a second. Each tick, the landing controller:

1. takes the marker position $\mathbf{t}$ in the camera frame from OpenCV's ArUco pose estimate,
2. rotates it into PX4's local NED frame using the camera mount and the aircraft's attitude,
   $\mathbf{p}_{tag} = \mathbf{p} + R(q)\,(R_{bc}\mathbf{t} + \mathbf{c})$,
3. steps the setpoint towards it, $\mathbf{p}^{sp} = \mathbf{p} + \operatorname{clamp}(0.7\,\mathbf{e},\ \pm 0.8\ \text{m})$,
4. descends 0.5 m only while the horizontal error is under 0.15 m, and stops 2 m above the
   marker to release the payload.

If the Pi stops sending, PX4 waits 1 s and hands control back to the pilot in position mode.

The full derivation, with the frames and the field-of-view limits, is in
[landing maths](docs/landing-math.md).

## Hardware

| Component | Specification |
|---|---|
| Frame | Carbon-fibre hexacopter, PX4 airframe 6001 (hexarotor x) |
| Flight controller | Pixhawk 6C, PX4 v1.17.0, EKF2 |
| Companion computer | Raspberry Pi 5, Ubuntu 24.04, ROS 2 Jazzy |
| Camera | Raspberry Pi Camera Module 3, facing down, CSI; 640 × 480 detection stream |
| Propulsion | 6 × BCUBE 3508 380 KV motors, 6 × 40 A ESCs, 12-inch propellers |
| Battery | 6S LiPo, 10 000 mAh (222 Wh) |
| Navigation | M9N GNSS with compass on a mast; no rangefinder |
| Links | uXRCE-DDS over UART (TELEM2) to the Pi; SiK telemetry radio; RC receiver (PPM) |
| Payload release | ESP32 + MG996R servo, commanded by the Pi over USB serial |
| Landing marker | ArUco `DICT_4X4_50`, 0.5 m × 0.5 m |

![Hardware wiring diagram: power in solid red, signal and control in dashed green](figures/report/fig1-2_system_architecture.png)

*Hardware wiring (report Fig. 1.2). The downward camera, on the Pi's CSI port, isn't drawn.*

Hardware cost: 97,800 BDT ([bill of materials](docs/hardware.md#bill-of-materials-report-table-81)).

## Documentation

| | |
|---|---|
| [System overview](docs/system-overview.md) | What runs where, and a delivery step by step |
| [Hardware](docs/hardware.md) | Parts, wiring, camera, weight and power, cost |
| [Software](docs/software.md) | ROS 2 nodes, topics, QoS, the OFFBOARD handshake |
| [Landing maths](docs/landing-math.md) | Pinhole model, frame transforms, control law, field of view |
| [Mission, payload and RTL](docs/mission-payload-rtl.md) | What exists for each mission phase |
| [Simulation](docs/simulation.md) | SITL results and why the multirotor was chosen |
| [Field tests](docs/field-tests.md) | Every logged flight, in numbers |
| [Lessons and limitations](docs/lessons-and-limitations.md) | What didn't work and what to do next |
| [Reproduce](docs/reproduce.md) | Re-run the analysis; set up simulation or hardware |
| [Known issues](docs/KNOWN_ISSUES.md) | Detailed list of code, data and report problems |

## Quick start: re-run the analysis

You don't need ROS for this. The log readers are pure Python.

```bash
git clone https://github.com/Electro121/Autonomous-UAV-Emergency-Delivery-System.git
cd Autonomous-UAV-Emergency-Delivery-System
python3 -m venv .venv && source .venv/bin/activate
pip install -r analysis/requirements.txt
bash analysis/reproduce.sh          # under a minute; writes analysis/work/
```

To build the ROS 2 package (Ubuntu 24.04, ROS 2 Jazzy):

```bash
sudo apt install python3-opencv python3-numpy ros-jazzy-cv-bridge
mkdir -p ~/hex_ws/src && cp -r ros2_ws/src/hexctl ~/hex_ws/src/
cd ~/hex_ws/src && git clone https://github.com/PX4/px4_msgs.git   # match your PX4 version
cd ~/hex_ws && colcon build && source install/setup.bash
ros2 run hexctl aruco_detector.py
```

> **Safety.** `hold_release.py` and `takeoff_hold_fix.py` arm the aircraft and switch it to
> OFFBOARD by themselves. Test with the propellers off first, and fly only with a pilot on the RC
> switch, somewhere you're allowed to fly.

[Reproduce](docs/reproduce.md) has the full setup, including PX4 parameters and the bag
recording command.

## Repository layout

```text
ros2_ws/src/hexctl/      onboard ROS 2 package (detector, controllers, take-off, battery)
simulation/              simulation-era nodes and 7 recorded SITL runs (CSV)
data/                    12 PX4 ULogs, 2 ROS 2 bags (MCAP), CSV exports, derived results
analysis/                scripts that turn data/ into results and figures; reproduce.sh
figures/                 report figures and article figures (Fig. 3–11 regenerated by reproduce.sh)
hardware/                hardware summary (points to docs/hardware.md)
docs/                    documentation pages, report PDF, data-deposit description
assets/                  website styles, diagrams (SVG), photos and short clips
tools/                   scripts that build the diagrams and the web media
index.html               project website
LICENSE                  MIT licence for the code
.github/workflows/       GitHub Pages deployment (static.yml)
```

## Media

All photos and video frames come from my own recordings of the aircraft. Nothing is
generated or stock. [`media/README.md`](media/README.md) lists every file with its source.
The diagrams are drawn from the code and the report by
[`tools/diagrams/make_diagrams.py`](tools/diagrams/make_diagrams.py).

Longer videos are on YouTube: [field flight](https://youtu.be/2NkyTLXFUvY) and
[simulation](https://youtu.be/0DffBvsbjrU).

## Related article

The flight-log analysis is the basis of an article submitted to *Drones*: *From Simulation to
Field: A Log-Based Failure Analysis of a Low-Cost Marker-Guided Landing Hexacopter Developed for
Emergency Delivery*. Its figures are in [`figures/paper/`](figures/paper/). The DOI will be added
once it's published.

The project report and the article were written with my project teammates and co-authors.

## Acknowledgements

Built on [PX4](https://px4.io/), [ROS 2](https://docs.ros.org/),
[Gazebo](https://gazebosim.org/) and [OpenCV](https://opencv.org/). ArUco markers:
S. Garrido-Jurado et al., *Pattern Recognition* 47(6), 2014. The analysis scripts were written
with help from a generative AI tool and checked against the original logs.

## Licence

Code is under the MIT licence ([`LICENSE`](LICENSE)). The data deposit proposes CC BY 4.0 for the
data and figures; there is no separate licence file for them in this repository yet.

The raw logs contain GNSS coordinates of the university test field.
