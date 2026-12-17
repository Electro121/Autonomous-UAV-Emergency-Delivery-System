# Software

All onboard code is one ROS 2 package,
[`ros2_ws/src/hexctl`](../ros2_ws/src/hexctl). It's written in Python and runs on the
Raspberry Pi 5 with Ubuntu 24.04 and ROS 2 Jazzy. PX4 itself is unmodified v1.17.0. The
simulation versions of the nodes are in
[`simulation/ros2_nodes_base`](../simulation/ros2_nodes_base).

![ROS 2 node and topic graph](../assets/diagrams/ros2-graph.svg)

## Nodes

| Node (script) | What it does | Status |
|---|---|---|
| `aruco_detector.py` | Detects the ArUco marker in `/camera/image_raw` and publishes its pose in the camera frame on `/aruco/pose`, plus an annotated `/aruco/debug_image` | Used in flights A and B |
| `aruco_compressed.py` | Shrinks the debug image to 160 × 120, JPEG quality 15, 5 Hz, on `/aruco/debug_image/compressed`, so it can be watched over Wi-Fi | Used (visible in Fig. S1) |
| `hold_release.py` | Landing controller: centres over the marker, descends in steps, holds at 2 m above it, triggers the payload release once | Most complete version; see "which version flew" below |
| `aruco_land_hold.py` | Same as `hold_release.py` without the release | |
| `aruco_landing.py` | Older controller that descends all the way. Uses unversioned PX4 topics | Superseded |
| `takeoff_hold_fix.py` | Arms, switches to OFFBOARD, climbs 5 m relative to home, holds. Lands if feedback goes stale or altitude error exceeds 3 m | Fixed version of `takeoff_hold.py` |
| `takeoff_hold.py` | The first take-off node (absolute $z = -5$ target, unversioned topics) | Its setpoint, (0, 0, −5), matches the one in log 53 |
| `battery_monitor.py` | Prints battery voltage, current, remaining charge; warns below 20 % | Diagnostic only |

The landing-control maths is in [landing maths](landing-math.md). The take-off, release and RTL
logic is in [mission, payload and RTL](mission-payload-rtl.md).

### Which version flew

The node versions that flew in flights A and B were edited on the Pi during testing and later lost.
The package here is from the Pi's workspace and was last built on 25 August. The flown node's
console output ([Fig. S1](../figures/paper/FigS1_flown_node_console.png)) prints the same
log lines with the same gain, so it was very close to `hold_release.py`. It still wasn't
identical: flight B went below the 2 m hold height, which `hold_release.py` would not do.

## Topics and QoS

| Topic | Type | Direction | QoS used in the code |
|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | camera driver → detector | RELIABLE, depth 10 |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | camera driver → detector | RELIABLE, depth 10 |
| `/aruco/pose` | `geometry_msgs/PoseStamped` | detector → controller | published RELIABLE (depth 10), subscribed BEST_EFFORT (depth 5) |
| `/aruco/debug_image` | `sensor_msgs/Image` | detector → compressor | |
| `/fmu/out/vehicle_local_position_v1` | `px4_msgs/VehicleLocalPosition` | PX4 → controller | BEST_EFFORT, VOLATILE, depth 1 |
| `/fmu/out/vehicle_attitude` | `px4_msgs/VehicleAttitude` | PX4 → controller | same |
| `/fmu/out/vehicle_status_v1` | `px4_msgs/VehicleStatus` | PX4 → controller | same |
| `/fmu/out/battery_status` | `px4_msgs/BatteryStatus` | PX4 → battery monitor | BEST_EFFORT, **TRANSIENT_LOCAL** |
| `/fmu/in/offboard_control_mode` | `px4_msgs/OffboardControlMode` | controller → PX4 | BEST_EFFORT, VOLATILE, depth 1 |
| `/fmu/in/trajectory_setpoint` | `px4_msgs/TrajectorySetpoint` | controller → PX4 | same |
| `/fmu/in/vehicle_command` | `px4_msgs/VehicleCommand` | controller → PX4 | same |

Some practical notes about these:

- **The `_v1` suffix.** PX4 v1.17 publishes versioned message topics such as
  `vehicle_local_position_v1`, as the bags show. The older nodes subscribe to the unversioned
  names and would get nothing from a v1.17 PX4. Use the newer nodes.
- **PX4 QoS.** PX4's uXRCE-DDS client publishes best-effort. A RELIABLE subscriber gets nothing
  at all, which is the most common "my node sees no data" problem. The newer nodes all use
  BEST_EFFORT + VOLATILE for PX4 topics. `battery_monitor.py` still uses TRANSIENT_LOCAL, so
  check that it actually receives data on your setup.
- **Camera QoS.** The detector subscribes RELIABLE. If your camera driver publishes with the
  best-effort "sensor data" profile, the subscription won't match. Either change the detector to
  `qos_profile_sensor_data` or configure the driver.

## The OFFBOARD contract with PX4

To fly in OFFBOARD, a node has to keep three promises:

1. Publish `OffboardControlMode` (with `position = True`) continuously, faster than 2 Hz. The nodes
   do it at 10 Hz. If it stops for `COM_OF_LOSS_T` = 1 s, PX4 leaves OFFBOARD.
2. Already be streaming setpoints *before* requesting OFFBOARD. The nodes stream for 2 s first
   (tick 20).
3. Send positions in PX4's local NED frame, metres, relative to the EKF origin, which is not
   necessarily the take-off point. Log 53 shows what happens otherwise.

Commands use `VehicleCommand` with `target_system = 1`, `target_component = 1` and
`from_external = True`:

| Purpose | Command | Params |
|---|---|---|
| Arm | `VEHICLE_CMD_COMPONENT_ARM_DISARM` (400) | param1 = 1 |
| OFFBOARD | `VEHICLE_CMD_DO_SET_MODE` (176) | param1 = 1 (custom), param2 = 6 (OFFBOARD) |
| Land | `VEHICLE_CMD_NAV_LAND` (21) | (in `takeoff_hold_fix.py` abort) |
| RTL | `VEHICLE_CMD_NAV_RETURN_TO_LAUNCH` (20) | (simulation node only) |

## Safety features in the code

| Feature | Where | Why |
|---|---|---|
| Wait for `xy_valid`, `z_valid` and an attitude message before arming | `hold_release.py`, `takeoff_hold_fix.py` | Don't latch a garbage home position |
| Hold height relative to home | both | Log 53 |
| Reject non-finite marker poses, tag positions and setpoints | `hold_release.py` | A NaN setpoint would be dangerous |
| Clamp each step to 0.8 m | controllers | A bad detection moves the setpoint by 0.8 m per axis at most |
| 3-frame confirmation and $0 < z \le 100$ m plausibility check | detector | Remove one-off false detections |
| Last-known marker position expires after 2 s | `hold_release.py` | Don't fly towards an old estimate forever |
| Warn when publishing setpoints while PX4 is not in OFFBOARD | `hold_release.py` | Makes a silent failsafe visible in the log |
| Release runs in a thread, once, with a 20 s timeout | `hold_release.py` | The release script must not block the heartbeat |

There is no geofence or battery check in the Pi code. Those were left to PX4's own failsafes, and
the RC safety pilot can always override.

## How the nodes were run

There are no launch files. During testing, each node was started by hand in its own `tmux`
window, over SSH from a laptop on Wi-Fi, and the flights were recorded with `ros2 bag record`
(MCAP). [Reproduce](reproduce.md) has the commands.

## OpenCV version

The detector uses the legacy ArUco API (`cv2.aruco.Dictionary_get`,
`DetectorParameters_create`, `estimatePoseSingleMarkers`). OpenCV 4.7 removed these functions.
Ubuntu 24.04's `python3-opencv` is 4.6, which works. A pip-installed `opencv-contrib-python` ≥ 4.7
will not. If you port it to the new API, use `cv2.aruco.ArucoDetector` and `cv2.solvePnP` with
the four corner points, and check that the pose matches.
