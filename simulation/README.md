# Simulation

The platforms were compared in **PX4 SITL + Gazebo + ROS 2** (report, Chapter 2). Results, the
differences from the field code and the corrections to the report are explained in
[docs/simulation.md](../docs/simulation.md). This file only lists what is in the folder.

| Folder | Contents |
|--------|----------|
| `ros2_nodes_base/` | Simulation-era versions of the ROS 2 nodes (from the Zenodo deposit) |
| `runs/` | Seven recorded SITL runs as CSV (vehicle attitude and local position, about 100 Hz) |

![ROS 2 package architecture used in simulation](../figures/report/fig3-1_ros2_simulation_architecture.png)

## Nodes (`ros2_nodes_base/`)

| File | Role |
|------|------|
| `aruco_d.py` | ArUco detector. It subscribes to the Gazebo camera of model `x500_mono_cam_down_0` in world `my_aruco_world` and publishes `/aruco/pose` and `/aruco/debug_image`. It contains the camera-noise generator (Gaussian, salt-and-pepper, motion blur, JPEG), which is commented out by default. |
| `takeoff_hold.py` | Lifecycle node: arm, switch to OFFBOARD, climb and hold. |
| `aruco_landing.py` | Lifecycle node `aruco_landing_controller`: P-controller centring over the marker and stepped descent. |
| `mission_controller_copy.py` | Drives the landing node's lifecycle transitions (configure → activate) through `/aruco_landing_controller/change_state`. |

## Recorded runs (`runs/`)

| File | Scenario (report §2.4) |
|------|------------------------|
| `Simulated_Flight_land_art_multirotor.csv` | Multirotor, marker landing, no noise |
| `Simulated_Flight_noise_land_art.csv` | Multirotor, marker landing with camera noise |
| `Simulated_Flight_hold_0ms_multirotor.csv` | Multirotor, hover, 0 m/s wind |
| `Simulated_Flight_takeoff_15ms_multirotor.csv` | Multirotor, 15 m/s wind |
| `Simulated_Flight_vtol_land_art.csv` | VTOL, marker landing, no noise |
| `Simulated_Flight_vtol_hold_0ms.csv` | VTOL, hover, 0 m/s wind |
| `Simulated_Flight_vtol_takeoff_15ms.csv` | VTOL, 15 m/s wind |

There is no CSV for the VTOL camera-noise landing. The report says that run failed to land.
`analysis/scripts/stage_a_log_analysis.py` recomputes the report's simulation statistics from these
files (output: `data/derived/sim_recomputed_report_metrics.csv`).

## Running the simulation

**Not included:** the Gazebo world `my_aruco_world` (with the marker model), the PX4 VTOL model setup and
any launch files. The steps below are the general workflow these nodes expect. They were **not run**
while preparing this repository.

```bash
# 1. PX4 SITL with the downward-camera x500 model (in your PX4-Autopilot checkout)
make px4_sitl gz_x500_mono_cam_down          # add your ArUco world, e.g. PX4_GZ_WORLD=my_aruco_world

# 2. Micro XRCE-DDS agent (PX4 <-> ROS 2)
MicroXRCEAgent udp4 -p 8888

# 3. Bridge the Gazebo camera into ROS 2 (topic names must match aruco_d.py)
ros2 run ros_gz_bridge parameter_bridge \
  /world/my_aruco_world/model/x500_mono_cam_down_0/link/camera_link/sensor/imager/image@sensor_msgs/msg/Image[gz.msgs.Image \
  /world/my_aruco_world/model/x500_mono_cam_down_0/link/camera_link/sensor/imager/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo

# 4. Nodes (needs px4_msgs built in your workspace)
python3 simulation/ros2_nodes_base/aruco_d.py
python3 simulation/ros2_nodes_base/takeoff_hold.py
python3 simulation/ros2_nodes_base/aruco_landing.py
python3 simulation/ros2_nodes_base/mission_controller_copy.py
```

The simulation demo video is on YouTube: <https://youtu.be/0DffBvsbjrU>.
