# System overview

This page explains how the whole system fits together: which computer does what, how they talk
to each other, and why I split the work the way I did. The details of each part are on their own
pages (see the [docs index](README.md)).

## The idea in one paragraph

GPS gets a drone to roughly the right place, but "roughly" means a few metres. That is fine for
finding a village and not fine for putting a box of medicine down in a small clearing. So a
printed ArUco marker (a 0.5 m black-and-white square) is laid on the ground at the drop point. The drone flies to the GPS position, looks straight down with a camera, finds the
marker, and uses it to line itself up before it comes down and releases the payload. After that
it flies home.

## What runs where

![System architecture](../assets/diagrams/system-architecture.svg)

There are two computers on the aircraft, and the split between them is the most important design
decision in the project.

| Part | Runs | Responsible for |
|---|---|---|
| **Pixhawk 6C** flight controller | PX4 v1.17.0 (NuttX) | Sensor fusion (EKF2), attitude and position control, motor outputs, failsafes, RC override, logging (ULog) |
| **Raspberry Pi 5** companion computer | Ubuntu 24.04, ROS 2 Jazzy | Camera capture, ArUco detection, the landing controller, payload trigger, ROS bag recording |
| **ESP32** microcontroller | Its own firmware (not in this repo) | Drives the MG996R servo that opens the payload latch |
| **Laptop** on the ground | QGroundControl, SSH | Mission planning and telemetry (QGC), starting and stopping the ROS 2 nodes (SSH + tmux over Wi-Fi) |
| **RC transmitter** | — | A human safety pilot who can take over at any time |

### Why two computers

PX4 is very good at keeping a multirotor in the air. It runs its estimator and control loops at
fixed rates on a real-time OS, and it has years of flight testing behind it. I did not want to
touch any of that. What PX4 cannot do on its own is look at a camera image and decide where the
marker is.

So the Pi does the "seeing" and the high-level decision, and only ever sends PX4 a **position
setpoint**, the same way a pilot moves the sticks in position mode. If the Pi crashes, freezes or
sends nothing, PX4 notices within a second (`COM_OF_LOSS_T = 1.0 s` in my logs) and switches to a
failsafe mode, and the safety pilot can take over. That is exactly what happened at the end of all
three logged OFFBOARD flights (log 53, flight A and flight B): PX4 dropped to position mode and the
pilot landed by hand. The [field tests](field-tests.md) page goes through each one.

Keeping the vision and landing code in ROS 2 on Linux also meant the same nodes could run
against PX4 SITL and Gazebo first, and only then on the Pi.

## How the pieces talk

| Link | Physical layer | Protocol | Carries |
|---|---|---|---|
| Pi ↔ Pixhawk | UART on TELEM2 | uXRCE-DDS (PX4's DDS client ↔ `MicroXRCEAgent` on the Pi) | PX4 uORB topics as ROS 2 topics: `/fmu/out/*` (state) and `/fmu/in/*` (commands) |
| Camera → Pi | CSI ribbon | a ROS 2 camera driver (which one was not recorded) | `/camera/image_raw`, `/camera/camera_info` |
| Pi → ESP32 | USB serial | Plain serial command, reply `OK RETURNED` | The release command |
| ESP32 → servo | PWM | — | Latch position |
| Pixhawk ↔ QGroundControl | SiK telemetry radio | MAVLink | Telemetry, mode changes, mission upload |
| RC → Pixhawk | RC receiver, PPM | — | Manual control and mode switch |
| Laptop ↔ Pi | Wi-Fi | SSH | Starting nodes, watching logs, viewing the compressed debug image |

The uXRCE-DDS bridge is what makes the design simple. PX4 publishes its internal topics (local
position, attitude, vehicle status, battery) directly into ROS 2, and listens on a few input
topics (offboard control mode, trajectory setpoint, vehicle command). My nodes never speak MAVLink.
They just subscribe and publish ROS 2 messages from the `px4_msgs` package.

## A delivery, step by step

![Mission profile](../assets/diagrams/mission-profile.svg)

The tag after each phase says what kind of evidence backs it. I use the same four labels
everywhere in these docs and on the website:

- **flight logs**: field-tested, and the PX4 ULog or ROS 2 bag that shows it is in [`data/`](../data/).
- **field-tested**: done in field testing during my FYDP, but the evidence here is a video or the
  project report, not one of the published logs.
- **simulation**: shown in PX4 SITL + Gazebo runs.
- **planned**: part of the design, not yet integrated.

1. **Request** *(planned)*. I made a small MIT App Inventor app that waits for a GPS fix and texts
   "SOS!", a message, the coordinates and a Google Maps link to a preset number. It works on its
   own, but it isn't connected to anything that dispatches the aircraft yet; a person reads the
   SMS and plans the flight.
2. **Take-off and climb** *(flight logs)*. Either the landing node arms the aircraft, switches PX4
   to OFFBOARD and holds 5 m above the point where it first got a valid position, or the safety
   pilot takes off in position mode and switches to OFFBOARD in the air. Log 53 is the first kind;
   the two marker flights in the bags are the second.
3. **Fly to the target** *(field-tested)*. A standard PX4 waypoint mission planned in
   QGroundControl. PX4 does all of the navigation; there is no custom navigation code. Autonomous
   waypoint navigation was achieved in field testing, but the log of that flight is not one of the
   twelve ULogs published here.
4. **Find the marker** *(flight logs)*. The detector runs on every camera frame and only publishes
   a pose after seeing the same marker in three consecutive frames.
5. **Centre and step down** *(flight logs)*. The controller nudges the aircraft toward the marker
   and only lets it descend, 0.5 m at a time, while it is within 0.15 m horizontally. The field
   logs say the most about this step, including where it struggled.
6. **Hold and release** *(field-tested)*. At 2 m above the marker the controller stops
   descending, holds, and runs the release script once. My videos from 28 August show the payload
   carried over the marker and then on the ground beside it.
7. **Return to launch** *(simulation)*. PX4's own RTL mode. The simulation node requests it
   automatically after delivery; the field node leaves it to the pilot or PX4's failsafes.

The [mission, payload and RTL](mission-payload-rtl.md) page goes through steps 2 to 7 in detail,
and the [landing maths](landing-math.md) page covers step 5.

## Which version of the code flew

This matters for anyone comparing the code with the logs, so I want to be upfront about it.

- `ros2_ws/src/hexctl/` is the package from the Pi's workspace, last built on 25 August 2026, before
  the two marker flights in the bags (stamped 26 August by the Pi, 28 August in my project records).
- The exact node versions that flew in those flights were modified on the Pi during testing and
  later lost. The console capture in
  [`figures/paper/FigS1_flown_node_console.png`](../figures/paper/FigS1_flown_node_console.png)
  shows the flown node logging the same `TRACKING | Drone (...) Tag (...) dist=... Step (...)`
  line that `hold_release.py` and `aruco_landing.py` print, with $k_p = 0.7$ steps. Its off-centre
  altitude target is −7.35 m rather than the simulation node's absolute −5 m. That fits a hold
  height of 5 m above a latched home, as in `hold_release.py`. So the flown node was very close to
  these files, but I can't say it was identical.
- `simulation/ros2_nodes_base/` holds the earlier simulation versions.

When I describe "the controller" in these docs I mean `hold_release.py` unless I say otherwise,
because it is the most complete version and the one I would start from today.
