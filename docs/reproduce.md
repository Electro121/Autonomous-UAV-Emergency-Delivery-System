# Reproduce

There are three levels of reproduction, from easiest to hardest:

1. **Re-run the analysis** from the published logs. This needs only Python, and I have tested it.
2. **Run the nodes in simulation.** This needs PX4 SITL, Gazebo and ROS 2. The world file is
   missing, so you'll have to make your own.
3. **Fly it.** This needs the hardware, and some parts of the payload chain are missing.

## 1. Re-run the analysis (tested)

The analysis scripts read the ULog and MCAP files with small pure-Python readers, so you don't
need ROS installed.

```bash
git clone https://github.com/Electro121/Autonomous-UAV-Emergency-Delivery-System.git
cd Autonomous-UAV-Emergency-Delivery-System
python3 -m venv .venv && . .venv/bin/activate
pip install -r analysis/requirements.txt      # numpy, pandas, matplotlib (pillow only for Fig. 1)
bash analysis/reproduce.sh
```

It takes about 20 s. Results go to `analysis/work/derived/` and figures to `analysis/work/figures/`.
Compare them with the committed copies:

```bash
for f in data/derived/*; do cmp -s "$f" "analysis/work/derived/$(basename "$f")" && echo "same  $f" || echo "DIFF  $f"; done
```

On 18 December 2026 (Python 3.12.3, NumPy 2.5.5, pandas 3.1.2, Matplotlib 3.11.2, in a fresh
venv) it took about 30 s and all 10 files were byte-identical. In an earlier run on 12 December
`stage_a_results.json` differed in the 16th significant digit of one number, which is
floating-point rounding and depends on the library versions. The PNG figures look the same but
are not byte-identical, because Matplotlib and font versions differ.

What each script does:

| Script | Input | Output |
|---|---|---|
| `stage_a_log_analysis.py` | simulation CSVs, flight-A CSV exports | `stage_a_results.json`, `sim_recomputed_report_metrics.csv`, `real_tracking_segments.csv` |
| `stage_a_ulog_analysis.py` | ULogs 50–61 | `ulog_flight_inventory.csv`, `ulog_log53_summary.json`, `ulog_baro_summary.json` |
| `gnss_health.py` | ULogs | `gnss_receiver_health.csv` |
| `bag_analysis.py` | each MCAP bag | `bag1849_results.json`, `bag1906_results.json` (mount/lag self-calibration, offsets, tracking losses) |
| `sensitivity_analysis.py` | both bags | `sensitivity_results.json` |
| `make_figures.py` | all of the above | Figures 3–11 |

## 2. Run the nodes in simulation (not re-tested)

You need Ubuntu 24.04, ROS 2 Jazzy, a PX4-Autopilot checkout with Gazebo, the Micro XRCE-DDS
agent, and a `px4_msgs` that matches your PX4 version.

```bash
# PX4 SITL with the downward-camera quad (inside PX4-Autopilot)
make px4_sitl gz_x500_mono_cam_down

# DDS agent
MicroXRCEAgent udp4 -p 8888
```

You will need a world with an ArUco marker. Make a `DICT_4X4_50` marker 0.5 m across (any ID),
put it on a flat ground plane, and bridge the camera topics into ROS 2. The exact `ros_gz_bridge`
command, with the topic names `aruco_d.py` expects, is in
[`simulation/README.md`](../simulation/README.md). Then run the four simulation nodes from
`simulation/ros2_nodes_base/`.

To print a marker for a real test:

```bash
python3 - <<'EOF'
import cv2
d = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)       # OpenCV <= 4.6
img = cv2.aruco.drawMarker(d, 0, 1000)                      # ID 0, 1000 px
cv2.imwrite("aruco_4x4_50_id0.png", img)
EOF
```

Print it so the **black square** (not the white border) is exactly 0.5 m. Otherwise
`marker_size` in the detector is wrong, and every distance scales with the error.

## 3. On the aircraft

### Companion computer

```bash
sudo apt update
sudo apt install python3-opencv python3-numpy \
     ros-jazzy-cv-bridge ros-jazzy-sensor-msgs ros-jazzy-geometry-msgs

mkdir -p ~/hex_ws/src && cd ~/hex_ws/src
cp -r /path/to/this/repo/ros2_ws/src/hexctl .
git clone https://github.com/PX4/px4_msgs.git    # check out the branch matching your PX4 release
cd ~/hex_ws && colcon build && source install/setup.bash
```

`package.xml` declares only `rclpy`, so `rosdep` won't install the rest. That is why the
`apt` line above lists them by hand.

You also need a camera driver that publishes `/camera/image_raw` and `/camera/camera_info` with a
real calibration, from the Raspberry Pi Camera Module 3 on the CSI port. Which driver I used isn't
recorded in the repository. A libcamera-based ROS 2 camera node (for example `camera_ros`) is
one option; check that the libcamera on your OS supports the Pi 5 and the Camera Module 3.
Calibrate the 640 × 480 stream with `camera_calibration` and publish the result as
`camera_info`. Wrong intrinsics give wrong distances.

### PX4

| Setting | Value used | Note |
|---|---|---|
| Firmware | PX4 v1.17.0 | |
| Airframe | 6001, Generic Hexarotor x | |
| uXRCE-DDS | on TELEM2 | `UXRCE_DDS_CFG` = TELEM2; set the baud rate to match the agent |
| `COM_OF_LOSS_T` | 1.0 s | offboard loss timeout |
| `COM_OBL_RC_ACT` | 0 | what PX4 does on offboard loss; 0 = position mode in these logs |
| `EKF2_HGT_REF` | 1 (GNSS) | this caused the origin drift; consider baro (0) or a rangefinder |

Start the agent on the Pi with the serial device and baud rate that match your wiring, for example:

```bash
MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600
```

### Running a test

The way I ran tests was one `tmux` window per process, over SSH:

```bash
ros2 run <your_camera_driver> ...                   # window 1
ros2 run hexctl aruco_detector.py                   # window 2
ros2 run hexctl aruco_compressed.py                 # window 3 (optional, for viewing)
ros2 bag record -s mcap /aruco/pose /camera/camera_info \
     /fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_attitude \
     /fmu/out/vehicle_status_v1 /fmu/out/vehicle_odometry \
     /fmu/out/vehicle_control_mode                      # window 4
ros2 run hexctl hold_release.py                     # window 5, last
```

`hold_release.py` **arms the aircraft by itself** one second after it gets valid feedback.
Start it only when you are ready to fly.

Before the first flight:

- Test with the propellers off. Check that it arms, switches to OFFBOARD, and that the
  setpoints in the log make sense.
- Check the mount rotation. Hold the aircraft over the marker, move it forward, and check that
  the tag's $x$ in NED moves the way you expect (section 3 of [landing maths](landing-math.md)).
- Make sure the safety pilot knows the mode switch and has used it. Every OFFBOARD flight in
  these logs ended with the pilot taking over.
- Fly where you are allowed to, away from people.

`servo_release.py` and the ESP32 firmware are not in the repository. Without them, the release
step logs an error and the controller carries on holding.
