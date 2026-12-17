# Field tests

This page covers the field-test flights whose logs are published in this repository: 12 PX4
ULogs from 8 August 2026 and two ROS 2 bags of marker flights from late August 2026. It also lists
the field videos. Other field tests from my FYDP, including the waypoint-navigation flight, are
described in the project report but their logs are not part of this data set.
All numbers come from the files in [`data/derived`](../data/derived), which
[`analysis/reproduce.sh`](../analysis/reproduce.sh) regenerates from the raw logs.

The short version:

- The Pi controlled PX4 in OFFBOARD through ROS 2, held position (0.11 m mean error in log 53) and
  tracked the marker at 26–30 detections per second.
- Marker-based positioning worked: in flight A's final descent window the camera-frame offset from
  the marker centre was **0.13–0.37 m**. Flight B descended to 1.4 m above the marker.
- Holding inside the 0.15 m descent threshold was the hard part. In OFFBOARD the
  attitude-corrected offset was under 0.15 m in about 15 % of detections, so descent was slow.
- Each logged OFFBOARD session ended with PX4's offboard-loss failsafe switching to position
  mode, and the safety pilot landing.
- Altitude reference and telemetry were the weak points: GNSS height drifted by metres, and the
  ground-station link dropped for 47 s in log 53.

![Overview of the logged field flights](../figures/paper/Fig4_field_flights.png)

## What was logged

| Date | Record | What happened | Modes |
|---|---|---|---|
| 8 Aug | ULogs 50, 57, 58, 61 | Manual flights (RC-armed), 50–124 s each | STAB, ALTCTL, POSCTL |
| 8 Aug | ULogs 51, 54, 55, 56, 59, 60 | Arm/disarm checks and short hops (≤ 6 s) | STAB |
| 8 Aug | ULog 52 | Companion-armed OFFBOARD attempt, 4.4 s, disarmed by the failure detector | STAB → OFFBOARD |
| 8 Aug | ULog 53 | Companion-armed OFFBOARD take-off and hold, 74.6 s | OFFBOARD → POSCTL → OFFBOARD |
| 28 Aug* | Bag 18:49 (flight A) | Marker tracking in OFFBOARD for 328 s | STAB → POSCTL → OFFBOARD → POSCTL |
| 28 Aug* | Bag 19:06 (flight B) | Marker tracking and descent in OFFBOARD for 21.5 s | STAB → POSCTL → OFFBOARD → POSCTL |

The ULogs list every mode PX4 entered. In these twelve logs only STAB, ALTCTL, POSCTL and
OFFBOARD appear; they are the hover, take-off and OFFBOARD tests from that day.

\* The Raspberry Pi's clock stamped the bags 26 August, but my project records put the marker
flights on 28 August. I couldn't verify the Pi's clock, so I use the recorded date. The PX4 logs for these flights are not in the
repository; I only have the ROS 2 bags, which carry PX4's position, attitude and status topics.

## Log 52: the first OFFBOARD attempt

The Pi armed the aircraft and switched to OFFBOARD. Within 4.4 s, and less than about 1 m off the
ground, the tilt reached 72° and PX4's failure detector disarmed it. I have not found the cause in
the log, so I'm not going to guess. I'm including it because it happened, and because a reader
should know the first attempt did not go well.

## Log 53: the 16 m climb

![Log 53 height: EKF, GPS and barometer](../figures/paper/Fig6_log53_height.png)

This flight used an early take-off-and-hold node (the logic in
[`takeoff_hold.py`](../ros2_ws/src/hexctl/scripts/takeoff_hold.py), whose default target is
$z = -5$). The log shows a single position setpoint in OFFBOARD, (0, 0, −5) in local NED, meaning
"5 m above the EKF origin". At arming, the EKF already placed the ground at $z = +11.27$ m. The
height reference was GNSS (see below), and the origin had most likely moved with GNSS height
drift. So "5 m above the origin" was 16.3 m above the ground.

| Measurement | Value |
|---|---|
| Climb, EKF / GPS / barometer | 16.36 / 16.54 / 16.12 m |
| Hold window | 15–53.4 s |
| Horizontal error vs setpoint in the hold | mean 0.11 m, p95 0.20 m, max 0.22 m |
| Vertical error vs setpoint | mean 0.02 m, max 0.12 m |
| Attitude in the hold | pitch −4.5° ± 0.6°, tilt max 6.2° |
| Hover current and voltage | 18.5 A at 24.0 V = **443 W** (no payload) |
| Last offboard message → failsafe | 52.36 s → 53.4 s (`COM_OF_LOSS_T` = 1 s) |
| GCS telemetry link lost | 18.2–64.8 s |
| Touchdown | manual, 5.7 m from the take-off point |

All three height sources agree, so the climb was real and not a sensor fault. The position hold
itself was good. When the Pi stopped sending, PX4 did exactly what it is configured to do: it
waited 1 s, switched to position mode, and the pilot brought it down.

What I changed because of this flight: both later nodes
([`takeoff_hold_fix.py`](../ros2_ws/src/hexctl/scripts/takeoff_hold_fix.py) and
[`hold_release.py`](../ros2_ws/src/hexctl/scripts/hold_release.py)) latch the home altitude
first and climb *relative* to it. `takeoff_hold_fix.py` also commands a landing if feedback
goes stale for 1 s or the altitude error exceeds 3 m.

### Altitude reference

The underlying problem is the altitude reference. PX4 was set to `EKF2_HGT_REF = 1` (GNSS
height) and there is no rangefinder. At rest on 8 August, the GNSS altitude at the start of each
log ranged from −0.2 m to 22.7 m. The barometer stayed in a much tighter band, 13.0–17.8 m. That
is why the EKF origin moved so much from one power-up to the next.

![GNSS and barometer altitude at rest across the 8 August logs](../figures/paper/Fig5_gnss_baro_at_rest.png)

## Flight A (bag 18:49): long tracking, final hold at about 3.7 m

![Flight A: attitude-corrected horizontal offset with flight modes](../figures/paper/Fig8_flightA_offset.png)

| | |
|---|---|
| Bag length | 755.8 s |
| Sequence | armed in STAB at 304.5 s, POSCTL at 317.2 s, **OFFBOARD 330.3–658.0 s**, failsafe to POSCTL, STAB at 721.4 s, disarmed at 731.9 s |
| Detections | 1468 in total, 1110 in OFFBOARD, 26–30 per second while visible |
| Offset in OFFBOARD (attitude-corrected) | mean 0.32 m, median 0.28 m, p95 0.54 m; **15.7 % under 0.15 m** |
| Final hold (641–658 s, about 3.7 m above the marker) | raw camera offset 0.13–0.37 m (mean 0.22 m); attitude-corrected mean 0.40 m, 0 % under 0.15 m |
| Touchdown | manual, 0.44 m from the marker estimate |

This was the longest OFFBOARD session. The marker went out of view several times. Twice there
were long gaps (129 s after 385.6 s and 123 s after 518.0 s) where the aircraft was off the marker and
the controller had nothing to track. The final descent window, at around 3.7 m, is where the
report's **0.13–0.37 m** centring offset comes from. That is the offset of the marker from the
image centre, converted to metres. Going one step further and correcting for the aircraft's
4–5° tilt, the horizontal distance between the aircraft and the marker averaged about 0.4 m.
That is outside the 0.15 m threshold, which is why the controller held height there instead of
stepping down.

I also found that the EKF ground level drifted by about 5 m during the flight. Without a
rangefinder, a "height above ground" read from the EKF would have been wrong by that much. The
controller avoids this because it measures height to the marker with the camera
([Fig. 7](../figures/paper/Fig7_flightA_ground_level.png)).

## Flight B (bag 19:06): descent to 1.4 m, then marker loss

![Flight B: offset and height during the OFFBOARD segment](../figures/paper/Fig10_flightB_offset.png)

| | |
|---|---|
| Sequence | armed in STAB at 124.9 s, POSCTL at 139.7 s, **OFFBOARD 222.0–243.5 s**, failsafe to POSCTL, disarmed at 274.4 s |
| Detections in OFFBOARD | 540; attitude-corrected offset mean 0.26 m; **15.4 % under 0.15 m** |
| Lowest point | about 1.4 m above the marker at 235.8 s |
| Marker lost | 235.8 s, a corner 4.9 px from the image edge; camera offset 0.14 m |
| After the loss | climbed to about 10–11 m above the marker; failsafe at 243.5 s |
| Touchdown | manual, 0.43 m from the marker estimate |

This was the closest the aircraft got to the marker under its own control. It descended to 1.4 m.
At that height, the formula in [landing maths, section 7](landing-math.md#7-why-the-marker-kept-leaving-the-image)
gives $h_{min} = 1.60$ m for a 0.14 m offset at 5° rotation. So even a small offset was enough to
push a corner out of the image, and the marker was lost.

Two things here don't match the current code, and I can't explain them from the logs:

- `hold_release.py` stops at 2 m above the marker, but flight B went down to 1.4 m.
- After the loss the aircraft climbed by several metres. The current code would hold position.

Both point to the flown version being different from the code in this repository, and that
version was lost (see [system overview](system-overview.md#which-version-of-the-code-flew)).

## How often was it "centred"?

![Fraction of time within each offset threshold](../figures/paper/Fig9_threshold_attainment.png)

The descent rule needs $d < 0.15$ m. In both flights that held about 15 % of the time in
OFFBOARD. The plot above shows the fraction of
detections under a range of thresholds, so you can see how much a looser threshold would have
allowed. [`sensitivity_results.json`](../data/derived/sensitivity_results.json) re-runs the
offset numbers with the time offset shifted by ±0.1–0.2 s, yaw by ±2° and similar
perturbations. Shifting the time offset or the yaw moves the 15 % figure by only a few points.
A constant attitude bias of 1–2° (for example, a camera mounted slightly crooked) moves it a lot:
anywhere from 0 % to 26 %. So the exact percentage depends on a calibration I don't have. In every
case, though, the final hold in flight A stays at 0.30–0.52 m, well outside the 0.15 m threshold.

## Tracking losses near the ground

![Tracking-loss events: minimum edge margin and h_min](../figures/paper/Fig11_tracking_loss.png)

For every gap in detections longer than 1 s, I projected the marker's four corners into the image
using the detected pose, and found the minimum distance to the image edge in the last 0.5 s
before the gap. Of the eight losses below 4.5 m, seven had a corner within 10 px of the edge, so the
marker had left the 38° × 29° field of view; the detector had not failed. The exception was at
326.5 s in flight A, in POSCTL, with an 83 px margin. Two losses at 6–7 m in flight B were also
edge exits. The losses at 8–10 m in flight A had margins of 95 px or more, so something else
caused those. The marker is only about 50 px wide at that height, but I haven't confirmed that
size was the reason.

## Videos

| Date | Video | What it shows | Matching log? |
|---|---|---|---|
| 14 Aug (from the WhatsApp file name, so maybe the day it was shared) | `Autonomous/Landing/VID-20260814-WA0014.mp4` | The aircraft descending over the marker | none found |
| 28 Aug (folder name) | `28 Aug/pagla ghora.mp4` and two others | The blue payload container carried under the frame, above the marker; later the payload on the ground beside the marker | possibly flight A or B (same date in my records), not matched |
| 2 Sep | `GUI/Screencast …` | A web ground-station dashboard | not a flight |

<video controls preload="none" poster="../assets/video/field-payload-hover-poster.webp" src="../assets/video/field-payload-hover.mp4" width="640"></video>

The 28 August videos show the payload delivery: the container carried under the frame over the
marker, and later on the ground at the marker's edge with the aircraft hovering beside it. This is
the field test of the payload delivery mechanism. The bags don't record the release script's
output, and I haven't matched the videos to a bag by time, so in this repository the evidence for
the release is the video rather than a log.

## Data quality notes

- GNSS: 14–16 satellites, HDOP about 0.8, in every log. The receiver reported its jamming state as
  "mitigated" in every sample from log 51 onwards ([`gnss_receiver_health.csv`](../data/derived/gnss_receiver_health.csv)).
  I haven't worked out how much that affected position.
- The image header stamps in both bags are 1.013 s behind the bag clock. The offline analysis
  corrects for this (see [landing maths, section 8](landing-math.md#8-timing-and-stale-data)).
- The marker position used for the touchdown distance is the mean estimate over the final tracking
  period. GNSS drift between that period and touchdown adds an uncertainty I can't remove.
- The raw logs include GNSS coordinates of the test field.
