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

Every capability in these pages carries one of four labels:

| Label | Meaning |
|---|---|
| **flight logs** | Field-tested, and the PX4 ULog or ROS 2 bag that shows it is in [`data/`](../data). You can check it with the scripts. |
| **field-tested** | Done in field testing during my FYDP. The evidence here is a video or the project report, not one of the published logs. |
| **simulation** | Shown in PX4 SITL + Gazebo runs. |
| **planned** | Part of the design, not yet integrated. |

Numbers marked as an *estimate* are calculations, not measurements.
