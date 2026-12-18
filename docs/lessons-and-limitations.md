# Lessons and limitations

This page sums up what my FYDP achieved, what was hard, what is missing from the repository,
and what I would do next. Each point is explained in more detail on the page it links to.

## What the system can and can't do today

This is the requirement evaluation from my FYDP, with the evidence for each line.

| Capability | Status | Evidence |
|---|---|---|
| Autonomous waypoint navigation | Achieved | field-tested; that flight's log is not among the published logs |
| Onboard marker detection | Achieved, with limitations | flight logs: 26–30 detections/s; losses near the image edge |
| Marker-based precision positioning | Demonstrated | flight logs: 0.13–0.37 m camera-frame offset in flight A's final descent; within 0.15 m about 15 % of the time |
| Payload delivery mechanism | Achieved | field-tested: 28 August videos; script and firmware not in the repo |
| Companion control of PX4 (OFFBOARD over uXRCE-DDS) | Achieved | flight logs: log 53, flights A and B |
| Autonomous landing on the marker | Demonstrated in simulation | simulation: touchdown 0.04–0.10 m from the marker |
| 15–30 min endurance with return reserve | Partly validated | estimate: 24 min (measured hover power) to 29 min (design) |
| Telemetry | Partly achieved | flight logs: ground-station link lost for 47 s in log 53 |
| Altitude control | Needs improvement | flight logs: GNSS-height origin drift, the 16 m climb in log 53 |
| Environmental robustness | Partly validated, in simulation | simulation: 15 m/s wind and camera-noise runs |
| Return to launch | Implemented in the simulation node; PX4 failsafe | simulation |
| SOS request app | Standalone app | not yet connected to dispatch |

## The main lessons

### 1. The camera's field of view decided almost everything

The 640 × 480 detection stream from the C270 webcam sees 38° × 29°. At 2 m that is a 1.4 m × 1.0 m patch of ground, for a 0.5 m
marker. Any offset of more than about 0.25 m, or any rotation of the marker in the image, pushes
a corner off the edge. Seven of the eight tracking losses below 4.5 m had a corner within 10 px of the
image edge, so the marker left the picture; the detector didn't fail.
([landing maths, section 7](landing-math.md#7-why-the-marker-kept-leaving-the-image))

**What I'd change:** a wider-angle camera, calibrated, and
a nested marker: a small marker inside a big one, so something is always in view.

### 2. A single threshold makes the altitude bang-bang

The controller descends while $d < 0.15$ m and climbs back to the hold height when it isn't. With
the aircraft wandering around 0.15–0.35 m, the setpoint flipped between the two, and the net
descent in the final 27 s of flight A was 0.05 m/s.
([landing maths, section 5](landing-math.md#a-side-effect-the-altitude-setpoint-flips-back-and-forth))

**What I'd change:** hysteresis, hold altitude (rather than climb) when off-centre, and make
the descent rate depend on the offset.

### 3. GNSS height is a poor altitude reference

With `EKF2_HGT_REF = 1` and no rangefinder, the EKF origin moved by metres between power-ups,
and the ground level drifted about 5 m during flight A. Combined with an absolute setpoint, that
gave the 16 m climb in log 53.
([field tests](field-tests.md#log-53-the-16-m-climb))

**What I'd change:** a downward rangefinder (one is cheap), baro as the height reference, and
setpoints always relative to a latched home. The code already does the last one.

### 4. Pure proportional control on a slow, delayed loop

The controller is a P-step on the position setpoint, updated at 10 Hz. It has no integral
term and doesn't use velocity, so all of the actual dynamics are left to PX4's position
controller. In flight A's final hold the offset stayed around 0.4 m and never converged. I can't
separate how much of that was the control law and how much was wind or estimate noise.

**What I'd change:** send velocity setpoints with a PI law, or use PX4's own precision-landing
mode (`PLD_*` parameters with a `landing_target_pose` input), which already handles search,
descent and retries.

### 5. Simulation was too kind

The x500 model in Gazebo, with a rendered camera and perfect height, touched down within 0.1 m.
None of the three real problems above appeared in simulation.
([simulation](simulation.md#what-the-simulation-did-not-capture))

**What I'd change:** simulate the real camera intrinsics (38° FOV, 640 × 480), add GNSS-height
drift, and use a hexacopter model. With those, the failures would probably have shown up before
the field.

### 6. Keep the code that flew

The node versions that flew were edited on the Pi and lost. Because of that, flight B can't be
fully explained from the code here. **What I'd change:** commit on the Pi before every flight
and record the git hash in the bag.

## Missing from the repository

| Item | Effect |
|---|---|
| `servo_release.py` and the ESP32 firmware | Payload release can't run from this repo |
| Camera driver, calibration file, launch files | You have to supply your own |
| Gazebo world `my_aruco_world` | Simulation needs a new world |
| PX4 logs (ULogs) for marker flights A and B | Only the ROS 2 bags are available |
| Exact flown node versions | See above |
| CAD for the frame mounts and payload latch | Not available |

The full list, including small code issues, is in [known issues](KNOWN_ISSUES.md).

## Next steps, in order

1. Add a rangefinder and switch the height reference. Re-fly the hold to check the altitude
   reference is fixed.
2. Fit a wide-angle camera, calibrate it, and repeat flight A's hold to see whether centring
   improves.
3. Add hysteresis and a PI or velocity law; check in a simulation with the real camera model.
4. Re-fly descent to 2 m, release, then RTL, with the full payload chain committed to the repo.
5. Only after that: a waypoint mission with a hand-over to the landing node.
