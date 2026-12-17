# Documentation

Read these in order if you're new to the project. Each page can also be read on its own.

| Page | What's in it |
|---|---|
| [System overview](system-overview.md) | What the system is, what runs where, and a delivery step by step, with how much evidence each step has |
| [Hardware](hardware.md) | Components, wiring, the camera question, weight and power, bill of materials |
| [Software](software.md) | ROS 2 nodes, topics and QoS, the OFFBOARD contract with PX4, built-in safety checks |
| [Landing maths](landing-math.md) | From pixels to a position setpoint: pose estimation, frame transforms, the control law, field of view |
| [Mission, payload and RTL](mission-payload-rtl.md) | Take-off, waypoint flight, release, return. What was built and what wasn't |
| [Simulation](simulation.md) | PX4 SITL + Gazebo runs, recomputed results, why the multirotor was chosen |
| [Field tests](field-tests.md) | Every logged flight, with numbers, figures and what went wrong |
| [Lessons and limitations](lessons-and-limitations.md) | What didn't work, what is missing, and what to do next |
| [Reproduce](reproduce.md) | Re-run the analysis, set up the simulation, set up the aircraft |
| [Known issues](KNOWN_ISSUES.md) | Detailed list of code, data and report problems |

Other material:

- [`report/`](report/): the project report (draft PDF), the source for design-stage numbers.
- [`zenodo/`](zenodo/): the description and metadata of the data deposit.
- [`UPLOADING.md`](UPLOADING.md): how large files and the deposit are handled.

## How to read the evidence labels

Every claim in these pages is backed by one of four kinds of evidence, and I say which:

| Label | Meaning |
|---|---|
| **flight logs** | Visible in the PX4 ULogs or ROS 2 bags in [`data/`](../data). You can check it with the scripts. |
| **simulation** | Shown only in PX4 SITL + Gazebo runs. |
| **code + video** | Implemented in the code and visible in a video, but no log records it. |
| **not in logs** | Planned or designed, but nothing published here shows it working. |

Numbers marked as an *estimate* are calculations, not measurements.
