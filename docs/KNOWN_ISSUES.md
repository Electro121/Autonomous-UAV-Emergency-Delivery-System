# Known issues and open points

These were found while organising the repository and rewriting the documentation. **No source code was
changed to fix them.** They are recorded here so you can decide what to do. Section E lists what was edited.

## A. ROS 2 package `ros2_ws/src/hexctl`

| # | File | Observation | Effect |
|---|------|-------------|--------|
| A1 | `hold_release.py` | Calls an external script at the hard-coded path `/home/axion/servo_release.py` to release the payload. **That script is not in the uploaded files.** Its comments say it talks over serial and waits up to about 12 s for an `OK RETURNED` reply (the ESP32 that drives the MG996R servo, per the report). | Payload release cannot run from this repository alone. Add `servo_release.py` (and the ESP32 firmware) to `hardware/` if you still have them, and make the path configurable. |
| A2 | — | The **ESP32 firmware** for the servo release is not in the uploaded files. | Same as A1. |
| A3 | `aruco_landing.py` | The copy in `src/` sets `land_z_threshold = 0.1`. The copy found in the colcon `install/` folder (last built 25 Aug 2026) has `-0.1`. The `src/` version is kept here as the source of truth. In this file the value is compared with the NED `z` (negative = up). | Which value was flown is unknown. Check before reuse. |
| A4 | `takeoff_hold.py`, `aruco_landing.py` | Both subscribe to `/fmu/out/vehicle_local_position` (and `aruco_landing.py` to `/fmu/out/vehicle_status`). The recorded flight bags show PX4 v1.17 publishing `/fmu/out/vehicle_local_position_v1` and `/fmu/out/vehicle_status_v1`, which `takeoff_hold_fix.py`, `aruco_land_hold.py` and `hold_release.py` use ("fix 02/05" comments). | With PX4 v1.17 the two older nodes probably receive no position data. Prefer the `_fix` / `hold_release` versions. |
| A5 | `aruco_detector.py` (and `simulation/ros2_nodes_base/aruco_d.py`) | Uses the legacy OpenCV ArUco API (`cv2.aruco.Dictionary_get`, `DetectorParameters_create`, `estimatePoseSingleMarkers`, `drawAxis`). These were removed in OpenCV 4.7+. | Works with OpenCV ≤ 4.6 (Ubuntu 24.04's `python3-opencv` is 4.6). A pip-installed OpenCV ≥ 4.7 breaks it. |
| A6 | `package.xml` | Declares only `rclpy`. The scripts also need `px4_msgs`, `sensor_msgs`, `geometry_msgs`, `cv_bridge`, OpenCV and NumPy. Description, licence and maintainer e-mail are still `TODO` placeholders. | `rosdep` will not install the missing dependencies. Install them yourself (see README). |
| A7 | — | The package has **no launch files**. The camera driver that publishes `/camera/image_raw` and `/camera/camera_info` on the Pi is not in the package, and nothing records which driver was used. | Each node has to be started by hand with `ros2 run`, and you need a camera node. |
| A8 | `battery_monitor.py` | Uses `TRANSIENT_LOCAL` durability. The newer nodes changed to `VOLATILE` to match PX4 ("fix 01/06" comments). | It may not receive `/fmu/out/battery_status`, depending on the PX4/uXRCE-DDS version. |
| A9 | `hold_release.py`, `aruco_land_hold.py` | These nodes **do not land**. They centre over the marker, descend to 2 m above it and hold. `hold_release.py` then triggers the servo once. Only `aruco_landing.py` descends all the way. | Fits a "hover and drop" delivery. The report describes "land, then release", so the text and this code differ. |
| A10 | `aruco_detector.py` | The camera-noise function (`add_image_noise`) is present but commented out. It was used only for the noise-robustness simulation. | None. This is intended. |
| A11 | Versions | The Zenodo deposit README says the node versions **flown** in the field "were modified and later lost". The `hexctl` package here comes from the Pi workspace `hex_ws` (last colcon build 25 Aug 2026, the day before the bag timestamps). Whether it matches the flown code exactly **cannot be verified** from the files. | Keep this in mind when you compare the code with the flight logs. |

Files left out on purpose (all generated or duplicate):
- `hex_ws/build/`, `hex_ws/install/`, `hex_ws/log/`: colcon build products, compiled `.pyc` files and 30 build logs. One older log shows a build that failed because `takeoff_hold_fix.py` was missing at the time. Later builds succeeded.
- `takeoff_hold_fixed.py`: present only in the build/install folders, and byte-identical to `takeoff_hold_fix.py`.
- `src/.vscode/settings.json`: contained only a personal absolute path.
- Empty `src/` and `include/hexctl/` folders inside the package.

## B. Analysis and figures

| # | Observation |
|---|-------------|
| B1 | `analysis/reproduce.sh` was run on 12 Dec 2026 in a Linux container with Python 3, NumPy, pandas and Matplotlib. It finished in about 20 s. 9 of the 10 files in `data/derived/` came out **byte-identical**. `stage_a_results.json` differs in one value only, in the 16th significant digit (0.9742277889491299 vs 0.9742277889491304), which is floating-point rounding. The regenerated PNG figures look the same but are not byte-identical (Matplotlib and font versions). Re-run on 18 Dec 2026 in a fresh venv (NumPy 2.5.5, pandas 3.1.2, Matplotlib 3.11.2): all 10 byte-identical. |
| B2 | `figures/src/make_fig1.py` needs `photos/side.jpg`, `photos/top1.jpg`, `diagrams/Fig1_system_architecture.png` and the Inter font. **The photos are not in the uploaded files**, so Figure 1 cannot be rebuilt. The finished `figures/paper/Fig1_vehicle_and_architecture.png` is included. |
| B3 | Two analysis scripts read the ULog/MCAP files with their own pure-Python readers (`ulog_reader.py`, `mcap_ros2_reader.py`), so they do not need ROS. They were not checked against the official `pyulog`/`mcap` libraries. |
| B4 | The raw logs contain GNSS coordinates of the university test field (also noted in the Zenodo README). Keep this in mind before making the repository public. |

## C. Report draft (`docs/report/FYDP_Final_Report_Draft.pdf`)

Inconsistencies noticed while reading. The PDF was **not** edited:
- Section 5.4 says "the VTOL was more robust under camera-noise condition". Sections 2.4.3, 4.2 and 5.2 say the VTOL **failed** to land under camera noise.
- Figure 2.8 (VTOL): the `dist_bottom` statistics are identical to the roll statistics of Figure 2.6. Figure 2.21: the `ax` and `ay` statistics are identical. These look like copy-paste errors.
- The Scenario 2 multirotor results give angle and acceleration values in "meters".
- Payload: the requirements (NFR6) say up to 500 g, chapter 3/5 say up to 2000 g, and Figure 4.3/4.4 go up to 6 kg.
- The list of figures uses "Figure 2.4" twice (roll and pitch plots).
- The simulations used a quadcopter model (PX4 `x500_mono_cam_down`, per `aruco_d.py`). The built vehicle is a hexacopter. The report explains this choice in Section 4.3.

## D. Found while rewriting the documentation (December 2026)

| # | Observation | What the docs now say |
|---|-------------|-----------------------|
| D1 | **Camera field of view.** The camera is a Logitech C270 HD Webcam. The calibration in the bags is for its 640 × 480 stream with $f_x$ = 930 px, a 38° × 29° field of view. That narrow view is the main limit on low-altitude tracking; anyone re-calibrating should use the same resolution, because the intrinsics depend on it. | [Hardware](hardware.md#camera) |
| D2 | **VTOL roll RMS.** The report and old README give 3.79° for the clean VTOL landing. Recomputed from the CSV it is 1.26°. 3.79 is the RMS of `dist_bottom` in the same run. | 1.26° ([simulation](simulation.md#corrections-to-the-report)) |
| D3 | **Waypoint navigation and RTL logs.** Waypoint navigation was achieved in field testing, but that flight's log is not among the 12 published ULogs (they contain STAB, ALTCTL, POSCTL and OFFBOARD only), and report Fig. 5.3 is a position hold. RTL is requested by the simulation node only. | Stated per capability ([mission](mission-payload-rtl.md)). Adding the waypoint flight log to `data/` would close this. |
| D4 | **Flight dates.** The bags are stamped 26 Aug 2026 by the Pi. My project records say 28 Aug 2026. The 28 Aug payload videos may show the same session; they have not been matched to a bag. | Both dates given ([field tests](field-tests.md)) |
| D5 | **Flight B goes below the 2 m hold**, to 1.4 m, then climbs after losing the marker. `hold_release.py` would hold at 2 m. More evidence that the flown version differed (A11). | Stated as unexplained |
| D6 | **Altitude setpoint flips.** With a single 0.15 m threshold, the altitude target alternates between "0.5 m lower" and the hold height (visible in Fig. S1). Mean descent rate over flight A's final 27 s: 0.05 m/s. | [Landing maths §5](landing-math.md#a-side-effect-the-altitude-setpoint-flips-back-and-forth) |
| D7 | **Last-known-marker branch descends blind.** In `hold_release.py`, for 0.5–2 s after losing the marker, it keeps descending 0.5 m per tick if more than 2 m above the last estimate, without checking centring. | Documented; no code change |
| D8 | **Camera QoS.** `aruco_detector.py` subscribes to the camera RELIABLE. A driver that publishes best-effort (`qos_profile_sensor_data`) would not match. | [Software](software.md#topics-and-qos) |
| D9 | **3D models** in the source media folder (`3D Models/*.zip`) look like third-party downloads (one dated 2023, Indonesian file names, a DS3225 servo rather than the MG996R). | Not used or presented as the project's design |
| D10 | **Old website images.** `hero.webp`, `hero-sm.webp`, `vehicle-side.webp` and `og-image.jpg` have no matching original photo and look smoothed/upscaled. `landing-flowchart.webp` contains drone clip-art. | Removed. The site now uses only frames and photos traceable to the source media ([media](../media/README.md)) |
| D11 | **Flight endurance.** The report's 29 min is a paper estimate at 366 W. Measured hover power in log 53 is 443 W, which gives about 24 min to 80 % depth of discharge. Neither is a measured flight time. | Both given as estimates ([hardware](hardware.md#flight-time)) |
| D12 | **`h_min` in the analysis** uses the vertical half-FOV for both image axes, so it is slightly conservative along the wider axis. | Noted in [landing maths §7](landing-math.md#7-why-the-marker-kept-leaving-the-image) |

## E. Changes made to existing files

No Python or ROS source file was changed. The README, the `README.md` files in the sub-folders, the docs
in `docs/` and the website were rewritten. The figures and the data were not touched.

`analysis/reproduce.sh`: the paths were changed from the Zenodo layout (`data/simulation`, `code/analysis`) to this repository's layout (`simulation/runs`, `analysis/scripts`). Nothing else changed. Outputs were checked as described in B1.
