# Hardware

![The hexacopter on the test field, August 2026](../assets/img/photos/field-side.webp)

The aircraft is a carbon-fibre hexacopter built from off-the-shelf parts. Everything here comes
from the project report (Sections 1.3, 2.4.2, 3.3 G and Table 8.1), the PX4 logs, and the
`camera_info` messages recorded in the ROS bags. I have marked the places where those sources
disagree.

## Components

| Subsystem | Part | Notes |
|---|---|---|
| Frame | Carbon-fibre hexacopter frame | PX4 airframe "Generic Hexarotor x geometry" (6001) |
| Flight controller | Pixhawk 6C | PX4 v1.17.0, EKF2 estimator (from the ULog headers) |
| Companion computer | Raspberry Pi 5 | Aluminium heatsink and fan, so it does not throttle during long tracking runs |
| Camera | Downward-facing camera on the Pi | See the note below |
| Motors | 6 × BCUBE 3508, 380 KV | |
| ESCs | 6 × 40 A | |
| Propellers | 12-inch | |
| Battery | 6S LiPo, 10 000 mAh | 22.2 V nominal, 222 Wh |
| Power | Power distribution board, PM02 power module, separate 5 V step-down converter | PM02 feeds the Pixhawk and measures battery voltage and current |
| GNSS | M9N receiver with compass, on a mast | The mast keeps the compass away from the power wiring |
| Links | RC receiver (PPM), SiK telemetry radio | |
| Payload release | ESP32 + MG996R servo | Triggered by the Pi over USB serial |
| Landing marker | ArUco `DICT_4X4_50`, 0.5 m × 0.5 m | `marker_size = 0.5` in the detector |

![Top view: Raspberry Pi 5 on the top plate, GNSS mast at the back](../assets/img/photos/top-view.webp)

### Which camera?

The report lists a Raspberry Pi Camera Module 3 on the CSI port. The camera that produced the
images in the logged flights does not match that. The `camera_info` messages in both bags say:

| | Value |
|---|---|
| Resolution | 640 × 480 |
| Focal length | f<sub>x</sub> = 930.2 px, f<sub>y</sub> = 933.7 px |
| Field of view | 2·atan(640 / 2f<sub>x</sub>) = **38.0°** horizontal, 2·atan(480 / 2f<sub>y</sub>) = **28.8°** vertical |

A Camera Module 3 at 640 × 480 would have a focal length of roughly 490 px (about 66° across). The
38° × 29° field of view is consistent with the article's architecture figure, which names a
**Logitech C270 USB webcam** for the logged flights. So treat the C270 as the camera that flew,
and the Camera Module 3 as what the report planned. The narrow field of view turned out to matter
a lot; see [why the marker kept disappearing](landing-math.md#7-why-the-marker-kept-leaving-the-image).

## Power and signal wiring

![Power and signal wiring](../assets/diagrams/power-and-signal-wiring.svg)

The 6S pack feeds the power distribution board, which feeds the six ESCs directly. Low-voltage
electronics are kept off the motor bus: the PM02 supplies the Pixhawk and reports battery voltage
and current, and a separate 5 V step-down converter supplies the rest. The report's reason for
this is to avoid brown-outs on the Pi when the motors draw a sudden current spike. I don't have
a wiring photo, so the diagram follows the report's description. In particular, the report does
not say where the servo gets its power.

## Weight and power

The report did a paper estimate before the build (Section 2.4.2). Later, log 53 gave me a real
hover measurement to compare with.

| Quantity | Design estimate (report) | Measured in log 53 |
|---|---|---|
| All-up mass | 3.749 kg (sum of parts) | ~3.8 kg (2.5 kg frame + 1.3 kg battery), no payload |
| Hover power | 366 W (6 × 22.2 V × 2.5 A, plus avionics) | **443 W** (18.5 A at 24.0 V) |
| Current per motor | 2.5 A (assumed) | about 3.1 A |

The design estimate assumed 2.5 A per motor. The measured hover current was about 3.1 A per
motor, so the real power draw was about 20 % higher.

### Flight time

With usable energy E and continuous power P, flight time is simply

$$t = \frac{E_{\text{usable}}}{P}, \qquad E_{\text{usable}} = 0.8 \times 22.2\ \text{V} \times 10\ \text{Ah} = 177.6\ \text{Wh}$$

The 80 % depth of discharge is there to protect the LiPo.

| Basis | Power | Hover time at 80 % DoD |
|---|---|---|
| Report estimate | 366.45 W | 29.1 min |
| Measured hover, log 53 (my calculation) | 443 W | **24.1 min** |

Neither number is a measured flight time. No flight in the logs drained the battery. The 24 min
figure is still more trustworthy because it uses a real current reading. It is hover with no
payload, so a loaded mission with transit, wind and a 20–30 % return reserve would be shorter.

Each motor carries about 3.8 kg × 9.81 / 6 ≈ 6.2 N (≈ 630 g of thrust) in hover.

### Payload versus endurance

The report also includes payload–endurance and payload–range curves up to 6 kg
([`fig4-3`](../figures/report/fig4-3_payload_vs_flight_time_power.png),
[`fig4-4`](../figures/report/fig4-4_payload_vs_range.png)). They are smooth model curves, not
measurements, and the report quotes different payload targets in different places (500 g in
the requirements, 2000 g in Chapters 3 and 5). The only payload actually flown, as far as my
videos show, is the small blue container in the photos below. I never weighed it for a log.

## Bill of materials (report, Table 8.1)

| Item | Qty | Cost (BDT) |
|---|---:|---:|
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

That is about US $800 at the time. The Pixhawk, GNSS and telemetry radio are not listed
separately in the table; I assume they are in "Others" or "accessories" but the report doesn't say.

## Payload mechanism

![Blue payload container under the hexacopter, hovering beside the marker, 28 August 2026](../assets/img/photos/hover-payload-over-marker.webp)

The payload, a small blue container, is carried under the centre of the frame between the landing
gear and held by a servo-driven latch. The ESP32 moves the MG996R servo
when the Pi asks it to. How the release is triggered in software is covered in
[mission, payload and RTL](mission-payload-rtl.md#payload-release).

What I don't have in this repository:

- the ESP32 firmware,
- `servo_release.py`, the Pi-side script that talks to the ESP32,
- CAD files for the latch I flew.

If you rebuild this, any servo latch that holds the payload with the servo unpowered will do.
That way a power failure doesn't drop the payload.
