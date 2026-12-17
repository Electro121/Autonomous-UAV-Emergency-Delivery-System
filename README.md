# Marker-guided emergency delivery hexacopter

A hexacopter that is meant to fly to a drop point, find an ArUco marker on the ground, centre
itself over it using a downward camera, and release a small payload. It runs PX4 on a Pixhawk 6C
and ROS 2 on a Raspberry Pi 5. It was our final-year design project, built and flown in Bangladesh
in 2026.

This repository has the onboard code, the simulation runs, every flight log I have, the scripts
that analyse them, and documentation that explains how it all works and how well it actually did.

![The hexacopter with the payload container, low over the landing marker](assets/img/photos/payload-low-over-marker.webp)

**Project website:** [`index.html`](index.html) has the same content as these docs, in a form that reads better in a browser. Open it locally or serve it with GitHub Pages.

## Where it stands

I want the status to be clear before anything else, so here it is:

| Part | Status | Evidence |
|---|---|---|
| Pi controls PX4 in OFFBOARD over uXRCE-DDS | Works | flight logs (3 flights) |
| ArUco detection and pose in flight (26–30 Hz) | Works | flight logs |
| Centring over the marker within 0.15 m | About 15 % of the time | flight logs |
| Descent towards the marker | Reached 1.4 m above it once, then lost the marker | flight logs (flight B) |
| Autonomous landing on the marker | 0.04–0.10 m from the marker in simulation | simulation only |
| Payload release (servo via ESP32) | Implemented; release script and firmware not in repo | code + video, no log |
| GPS waypoint mission | Planned as a standard PX4 mission | **not in any log** |
| Return to launch | Only in the simulation node | **not in any log** |

Every logged OFFBOARD flight ended with PX4 failing safe to position mode and the safety pilot
landing by hand. The [field tests](docs/field-tests.md) page explains why. In short: a narrow
38° camera, GNSS-based height that drifted by metres, and an altitude rule that kept flipping
between "descend" and "climb back".

## How it works

![System architecture](assets/diagrams/system-architecture.svg)

PX4 does all of the flying: estimation, position control and failsafes. The Pi only sends
position setpoints, ten times a second. Each tick, the landing controller:

1. takes the marker position $\mathbf{t}$ in the camera frame from OpenCV's ArUco pose estimate,
2. rotates it into PX4's local NED frame using the camera mount and the aircraft's attitude,
   $\mathbf{p}_{tag} = \mathbf{p} + R(q)\,(R_{bc}\mathbf{t} + \mathbf{c})$,
3. steps the setpoint towards it, $\mathbf{p}^{sp} = \mathbf{p} + \operatorname{clamp}(0.7\,\mathbf{e},\ \pm 0.8\ \text{m})$,
4. descends 0.5 m only while the horizontal error is under 0.15 m, and stops 2 m above the
   marker to release the payload.

If the Pi stops sending, PX4 waits 1 s and hands control back to the pilot in position mode.

The full derivation, with the frames and the field-of-view limits, is in
[landing maths](docs/landing-math.md).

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
pip install -r analysis/requirements.txt
bash analysis/reproduce.sh          # about 20 s; writes analysis/work/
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
```

## Media

All photos and video frames come from the team's own phone recordings of the aircraft. Nothing
is generated or stock. [`media/README.md`](media/README.md) lists every file with its source.
The diagrams are drawn from the code and the report by
[`tools/diagrams/make_diagrams.py`](tools/diagrams/make_diagrams.py).

Longer videos are on YouTube: [field flight](https://youtu.be/2NkyTLXFUvY) and
[simulation](https://youtu.be/0DffBvsbjrU).

## Related article

The flight-log analysis is the basis of an article submitted to *Drones*: *From Simulation to
Field: A Log-Based Failure Analysis of a Low-Cost Marker-Guided Landing Hexacopter Developed for
Emergency Delivery*. Its figures are in [`figures/paper/`](figures/paper/). The DOI will be added
once it's published.

## Acknowledgements

Built on [PX4](https://px4.io/), [ROS 2](https://docs.ros.org/),
[Gazebo](https://gazebosim.org/) and [OpenCV](https://opencv.org/). ArUco markers:
S. Garrido-Jurado et al., *Pattern Recognition* 47(6), 2014. The analysis scripts were written
with help from a generative AI tool and checked against the original logs.

## Licence

There is no `LICENSE` file yet. The data deposit proposes MIT for code and CC BY 4.0 for data and
figures. Until a licence file is added, default copyright applies.

The raw logs contain GNSS coordinates of the university test field.
