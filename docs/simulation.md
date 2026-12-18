# Simulation

Before building anything, I compared two airframes in PX4 SITL with Gazebo and ROS 2: a
multirotor and a VTOL (report, Chapter 2). The landing logic was first written and tested here.
This page explains what was simulated, what the recorded runs show, and how far the
simulation is from the real aircraft.

<video controls preload="none" poster="../assets/video/sim-precision-landing-poster.webp" src="../assets/video/sim-precision-landing.mp4" width="640"></video>

*Gazebo and QGroundControl during a simulated marker landing (screen recording, shortened).*

## Setup

| | |
|---|---|
| Simulator | PX4 SITL + Gazebo, with ROS 2 through the Micro XRCE-DDS agent over UDP |
| Vehicle model | `x500_mono_cam_down`: PX4's **quadcopter** with a downward camera, not the hexacopter |
| World | `my_aruco_world`, a flat ground plane with an ArUco marker (the world file is not in the repository) |
| Nodes | [`simulation/ros2_nodes_base/`](../simulation/ros2_nodes_base) |

The simulation nodes differ from the field nodes in a few ways that matter:

| | Simulation `aruco_landing.py` | Field `hold_release.py` |
|---|---|---|
| Topics | `/fmu/out/vehicle_local_position`, `vehicle_status` (unversioned) | `_v1` topics, as PX4 v1.17 publishes them |
| Hold altitude | absolute $z = -5$ m | $z_{home} - 5$ m |
| Descent | all the way, while centred, until $z > -0.1$ m (10 cm above the origin) | stops at 2 m above the marker |
| After touchdown | logs "Releasing Payload…" (no actual release), then sends `VEHICLE_CMD_NAV_RETURN_TO_LAUNCH` 5 s later | triggers the servo script once, holds |
| Lost marker | flies to the last known position; descends only while above $z = -1$ m | time-boxed: 0.5 s / 2 s rules |
| Startup | lifecycle node, activated by `mission_controller_copy.py` | plain node, starts on launch |

The centring and descent law ($k_p = 0.7$, 0.8 m clamp, 0.15 m threshold, 0.5 m steps) is the same
in both versions. [Landing maths](landing-math.md) explains it.

## Recorded runs

Seven SITL runs were saved as CSV ([`simulation/runs/`](../simulation/runs)). I recomputed the
report's statistics from them with
[`stage_a_log_analysis.py`](../analysis/scripts/stage_a_log_analysis.py). The results are in
[`sim_recomputed_report_metrics.csv`](../data/derived/sim_recomputed_report_metrics.csv) and
[`stage_a_results.json`](../data/derived/stage_a_results.json).

![Simulated landing trajectories](../figures/paper/Fig3_sim_landings.png)

### Marker landing

| Run | Roll RMS | Pitch RMS | Touchdown from origin | Mean descent rate |
|---|---:|---:|---:|---:|
| Multirotor, clean camera | 0.99° | 1.15° | 0.04 m | 0.47 m/s |
| Multirotor, camera noise | 0.84° | 1.08° | 0.06 m | 0.41 m/s |
| VTOL, clean camera | 1.26° | 1.37° | 0.10 m | 0.47 m/s |
| VTOL, camera noise | — | — | **did not land** (no CSV saved) | — |

The touchdown distance is measured from the PX4 local origin. It equals the marker error only if
the marker sits at the origin in the Gazebo world. I believe it does, but I could not check
because the world file is missing.

"Camera noise" means the `add_image_noise()` function in the detector was switched on. It adds
Gaussian noise (σ = 8 grey levels), 0.2 % salt-and-pepper pixels, a 3–5 px motion blur on 30 % of
frames, and JPEG re-compression at quality 70–95.

### Hover and wind

| Run | Roll RMS | Pitch RMS |
|---|---:|---:|
| Multirotor hover, no wind | 0.13° | 0.51° |
| VTOL hover, no wind | 0.98° | 0.29° |
| Multirotor take-off, 15 m/s wind | 1.99° | 8.15° |
| VTOL take-off, 15 m/s wind | 3.59° | 3.15° |

![Normalised comparison of the two platforms (report Fig. 4.1)](../figures/report/fig4-1_normalised_performance_heatmap.png)

## Corrections to the report

Recomputing from the CSVs turned up some errors in the report, which I've fixed here:

- **VTOL clean landing roll RMS is 1.26°, not 3.79°.** 3.79 is the RMS of `dist_bottom` in the
  same run, which looks like a copy-paste error in the table.
- In the VTOL table, the `dist_bottom` statistics are identical to the multirotor's roll
  statistics. In another table, the `ax` and `ay` statistics are identical. Both look like copy
  errors in the report; the CSV values above are the correct ones.
- One section says the VTOL "was more robust under camera noise". The run logs and the rest
  of the report say the opposite: the VTOL failed to land with camera noise.

The full list is in [known issues, section C](KNOWN_ISSUES.md#c-report-draft-docsreportfydp_final_report_draftpdf).

## Why I chose the multirotor

The report weighs landing precision, robustness, cost and mechanical complexity (Section 4.5).
In these runs the multirotor landed closer to the marker (0.04–0.06 m against 0.10 m) and still
landed with a noisy camera, while the VTOL did not. The VTOL did handle crosswind on take-off
better (pitch RMS 3.15° against 8.15°). A multirotor is also simpler to build and maintain. So the multirotor was
selected for the build.

The simulation used a quadcopter, but I built a **hexacopter**. The report's reasoning
(Section 4.3) is that the landing code only sends position setpoints, so the number of rotors
doesn't change it; PX4 handles the motors. Six rotors also give more thrust margin, which helps
with disturbance rejection and payload, and some tolerance to a motor failure. I haven't tested
that motor-failure tolerance.

## What the simulation did not capture

It is worth being clear about why the simulation looked so much better than the field:

| | Simulation | Field |
|---|---|---|
| Camera | Gazebo rendered camera | Logitech C270 HD Webcam, 640 × 480 stream at 38° × 29°, real lighting and motion |
| Height reference | perfect | GNSS height with metres of drift |
| Airframe | PX4's x500 quadcopter model | 3.8 kg hexacopter |
| Wind | none, or 15 m/s set in the simulator | real wind, not measured |
| Result | touchdown within 0.04–0.10 m | never centred within 0.15 m for long enough to descend to the ground |

The biggest gap is the camera. Small offsets that the simulated camera tolerated were enough
to push the marker out of the real camera's narrow view.

## Running it

The Gazebo world and launch files are not in the repository. The steps in
[`simulation/README.md`](../simulation/README.md) describe the general workflow, but I have not
re-run them from this repository.
