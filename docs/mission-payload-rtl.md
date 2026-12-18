# Mission, payload release and return

The mission I designed for my FYDP is a full delivery: take off, fly a GPS waypoint mission to
the drop zone, find the marker, centre over it, release the payload, then return to launch. This
page goes through each phase, how it is implemented, and what evidence for it is in the repository.

![Mission profile, with how much evidence each phase has](../assets/diagrams/mission-profile.svg)

| Phase | How it is implemented | Status | Evidence in this repository |
|---|---|---|---|
| SOS request | MIT App Inventor app, sends an SMS with the GPS fix | planned (standalone app works) | App screenshots |
| Take-off and hold | `takeoff_hold_fix.py`, `hold_release.py` | flight logs | Log 53, flights A and B |
| GPS waypoint flight | Standard PX4 mission from QGroundControl | field-tested (achieved) | The log of that flight is not among the 12 published ULogs |
| Marker search and centring | `aruco_detector.py` + `hold_release.py` | flight logs | Flights A and B |
| Stepped descent | `hold_release.py` | flight logs | Flight B reached 1.4 m above the marker |
| Payload release | `hold_release.py` → `servo_release.py` → ESP32 + MG996R | field-tested (achieved) | Videos of 28 August; the release script and firmware are not in the repo |
| Return to launch | PX4 RTL, requested by the simulation node | simulation | SITL code; not part of the published field logs |

## Take-off and hold

There are two ways the system gets into the air:

1. **Companion take-off.** `takeoff_hold_fix.py` or `hold_release.py` arms the aircraft, switches to
   OFFBOARD and climbs 5 m above the latched home position (see the handshake in
   [landing maths, section 10](landing-math.md#10-arming-and-the-offboard-handshake)).
   Log 53 was this kind of flight.
2. **Pilot take-off.** The safety pilot takes off in position mode, flies near the marker and
   switches to OFFBOARD. Flights A and B were flown like this.

`takeoff_hold_fix.py` adds three safety checks that the first version did not have:

| Check | Limit | Action |
|---|---|---|
| Target | `position` parameter, default $[0, 0, -5]$, applied **relative** to the latched home | climb relative, never absolute |
| Home altitude | latched $\lvert z_{home}\rvert > 2$ m | warn that the EKF origin is offset |
| Feedback age | no position message for 1 s (after a 50-tick grace period) | abort and command PX4 to land |
| Altitude error | more than 3 m from the target (after the grace period) | abort and command PX4 to land |

Both checks would have caught log 53, where the aircraft went 11 m past its intended height.
There is a separate safety net in PX4 itself. If the Pi stops sending, PX4 leaves OFFBOARD after
`COM_OF_LOSS_T` (1 s) and falls back to position mode for the pilot. That happened at the end of
all three logged OFFBOARD flights.

## Waypoint navigation

There is no custom navigation code, by design. The route is a normal PX4 mission planned and
uploaded in QGroundControl, and PX4 flies it with its own mission mode, using GNSS. Autonomous
waypoint navigation was achieved in field testing during my FYDP.

Two things to know if you look for it in the data:

- The twelve published ULogs are from 8 August and contain manual, position-hold and OFFBOARD
  flights only. The waypoint flight's log is not among them. The report's trajectory figure
  ([Fig. 5.3](../figures/report/fig5-3_gps_trajectory_vs_setpoint.png)) shows a position hold,
  not a route.
- The hand-over from the mission to the landing node is not automated in the code here. In the
  published marker flights, the pilot brought the aircraft near the marker and switched to
  OFFBOARD. Automating that switch (detect "mission item reached", then start the landing node) is
  the obvious next step.

## Payload release

![Payload release sequence](../assets/diagrams/payload-release-sequence.svg)

The release chain has three parts:

1. **`hold_release.py`** (in this repo). When $h = z_{tag} - z \le 2$ m, it sets
   `release_triggered` and runs `python3 /home/axion/servo_release.py` in a background thread,
   with a 20 s timeout. It runs exactly once per flight. Running it in a thread keeps the 10 Hz
   setpoint loop and the OFFBOARD heartbeat going while the release script waits.
2. **`servo_release.py`** (missing). According to the comments in `hold_release.py`, it sends a
   command to the ESP32 over a USB serial link and waits up to about 12 s for the reply `OK RETURNED`.
3. **ESP32 firmware** (missing). It drives the MG996R servo that opens the latch. From the reply
   text I assume it also returns the servo to its closed position, but I can't check that.

`hold_release.py` logs the script's exit code and output, so a failed release is visible in the ROS
log. It does **not** check that the payload actually fell. The report proposes servo-position or
weight sensing for that (FR4), but it was not built.

### What the videos show

![The hexacopter descending towards the marker with the payload container under its frame](../assets/img/photos/payload-descent-over-marker.webp)

On 28 August the aircraft flew with the blue payload container carried under the frame, down
towards the marker. A later clip shows the container sitting on the marker, with the aircraft on
the grass beside it. The payload delivery mechanism worked in the field. The bags
don't record the release script's output, so in this repository the evidence is the video, not a
log.

### Hover-and-drop versus land-and-release

The report describes "land, then release". `hold_release.py` does something different: it holds
at 2 m and releases from the air. That fits what the field tests showed. Below about 1.5 m the
narrow camera loses the marker at even a 0.15 m offset (see
[landing maths, section 7](landing-math.md#7-why-the-marker-kept-leaving-the-image)). At 2 m the
marker stays in view, and the aircraft never has to touch down on uneven ground. The trade-off
is that the payload falls 2 m, so it has to survive the drop.

## Return to launch

PX4 has its own RTL mode. It climbs to `RTL_RETURN_ALT`, flies home and lands, and it is also
PX4's failsafe action for cases such as low battery, when configured. In my code, the node that
requests it automatically is the **simulation** landing node: five seconds after it decides it has landed,
it stops the offboard heartbeat and sends `VEHICLE_CMD_NAV_RETURN_TO_LAUNCH`. `hold_release.py`
does not request RTL. After the release it just keeps holding, and the pilot takes over.

The report's requirements (FR6, NFR1) ask for RTL on low battery and after delivery, with 20–30 %
battery kept in reserve. `battery_monitor.py` only prints voltage, current and remaining charge,
and warns below 20 %. It doesn't trigger anything. PX4's own low-battery failsafe would be the
right place for an automatic RTL, but I don't have evidence of how it was configured.

To finish the mission properly, the next step would be: after the release returns `OK`, send
`VEHICLE_CMD_NAV_RETURN_TO_LAUNCH`, as the simulation node does. It would need testing first with
a pilot ready on the switch.

## The SOS app

![SOS app user interface and blocks](../assets/img/sos-app.webp)

The request side is a small MIT App Inventor app. When it gets a GPS fix, it sends an SMS with
"SOS!", a short message, the latitude and longitude, and a Google Maps link to a preset number.
It doesn't talk to the drone or the ground station. Someone has to read the SMS and plan the
flight.
