# Lessons and limitations

This page brings together what didn't work, what is missing, and what I would do next. Each
point is explained in more detail on the page it links to.

## What the system can and can't do today

| Claim | Status |
|---|---|
| Companion computer controls PX4 in OFFBOARD over uXRCE-DDS | **Shown in logs** (log 53, flights A and B) |
| Marker detection and pose estimation in flight at 26–30 Hz | **Shown in logs** |
| Attitude-corrected marker position in the local frame | **Shown in logs** (mount and timing self-calibrated offline) |
| Centring within 0.15 m | **Only 15 % of the time** in OFFBOARD |
| Autonomous descent to 2 m and hold | Partly: flight B got to 1.4 m, then lost the marker |
| Autonomous landing on the marker | **Simulation only** (0.04–0.10 m) |
| Payload release | **Code + video**; script and firmware missing; no log |
| GPS waypoint mission to the drop zone | **Not in any log** |
| Return to launch | **Simulation code only** |
| SOS request app | Standalone app; not connected |
| 24–29 min hover endurance | **Estimate** from hover power, not a measured flight |

## The main lessons

### 1. The camera's field of view decided almost everything

The camera that flew sees 38° × 29°. At 2 m that is a 1.4 m × 1.0 m patch of ground, for a 0.5 m
marker. Any offset of more than about 0.25 m, or any rotation of the marker in the image, pushes
a corner off the edge. Every low-altitude tracking loss I looked at was a corner leaving the
image, not a failed detection.
([landing maths, section 7](landing-math.md#7-why-the-marker-kept-leaving-the-image))

**What I'd change:** a wide-angle camera (the Camera Module 3 the report planned, or a
wide-angle variant), and a nested marker: a small marker inside a big one, so something is
always in view.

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
