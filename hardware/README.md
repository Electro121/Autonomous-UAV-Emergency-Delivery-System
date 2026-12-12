# Hardware

All information here comes from the project report (`docs/report/FYDP_Final_Report_Draft.pdf`,
Sections 1.3, 2.4.2, 3.3 G and Table 8.1) and the PX4 logs. No CAD files, wiring diagrams or firmware were in
the uploaded material.

![Hexacopter on the landing marker](../figures/report/fig5-1_hardware_hexacopter.png)

## Architecture

![Power and control architecture](../figures/report/fig1-2_system_architecture.png)

| Subsystem | Component (as stated in the report) |
|-----------|--------------------------------------|
| Airframe | Carbon-fibre hexacopter frame (PX4 airframe "Generic Hexarotor x geometry", 6001) |
| Flight controller | Pixhawk 6C (PX4 v1.17.0, EKF2 estimator) |
| Companion computer | Raspberry Pi 5, connected to the Pixhawk over UART (uXRCE-DDS → ROS 2) |
| Camera | Raspberry Pi Camera Module 3, facing down, on the CSI interface |
| Propulsion | 6 × BCUBE 3508 380 KV brushless motors, 6 × 40 A ESCs, 12-inch propellers |
| Power | 10 000 mAh 6S LiPo (22.2 V nominal), power distribution board, PM02 power module, separate 5 V step-down converter |
| Navigation | GPS/GNSS module on a mast |
| Links | RC receiver (manual override), telemetry radio to the ground station |
| Payload release | ESP32 driving an MG996R servo, triggered by the Pi (see `hold_release.py`) |
| Landing marker | ArUco, dictionary `DICT_4X4_50`, 0.5 m × 0.5 m (`marker_size = 0.5` in the code) |

## Weight and power estimate (report, Section 2.4.2)

| Quantity | Value |
|----------|-------|
| Total operating weight | 3749 g (calculated) |
| Total estimated electrical power | 366.45 W (motors 6 × 22.2 V × 2.5 A, plus avionics) |
| Battery energy | 222 Wh (177.6 Wh usable at 80 % depth of discharge) |
| Estimated flight time | 36.4 min theoretical, 29.1 min at 80 % DoD |

These are design calculations from the report, not measured values.

## Bill of materials and cost (report, Table 8.1)

| Item | Qty | Cost (BDT) |
|------|-----|-----------:|
| Carbon-fibre frame | 1 | 13,000 |
| Brushless motors | 6 | 24,000 |
| ESC 40 A | 6 | 12,000 |
| Propellers | 6 pairs | 7,000 |
| Other accessories (hexacopter set) | — | 7,000 |
| Remote controller | 1 | 4,800 |
| RPi Camera Module 3 | 1 | 2,500 |
| AC charger | 1 | 3,500 |
| LiPo battery | 1 | 12,000 |
| Raspberry Pi 5 | 1 | 8,000 |
| Others | — | 4,000 |
| **Total hardware** | | **97,800** |

## Missing items

The payload-release helper `servo_release.py` (called by `hold_release.py`) and the ESP32 servo
firmware were not in the uploaded files. If you still have them, put them in this folder, for example
`hardware/payload_release/servo_release.py` and `hardware/payload_release/esp32_firmware/`, and update
the path in `ros2_ws/src/hexctl/scripts/hold_release.py`. See `docs/KNOWN_ISSUES.md` (A1, A2).
