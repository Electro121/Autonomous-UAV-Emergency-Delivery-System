# Mission, payload release and return

The plan in the report is a full delivery: take off, fly a GPS waypoint mission to the drop zone,
find the marker, land or hover, release the payload, then return to launch. This page goes
through each of those phases and says how much of it was built and tested.

![Mission profile, with how much evidence each phase has](../assets/diagrams/mission-profile.svg)

| Phase | Built? | Evidence |
|---|---|---|
| SOS request (phone app) | Yes, as a standalone app | Screenshots of the app; not connected to the drone |
| Take-off and hold | Yes (`takeoff_hold_fix.py`, `hold_release.py`) | Log 53 (with the 16 m climb), flights A and B |
| GPS waypoint flight | No custom code; meant to be a PX4 mission | **Not in any published log** |
| Marker search and centring | Yes | Flights A and B |
| Descent | Yes | Flight B reached 1.4 m above the marker |
| Payload release | Yes, partly (`hold_release.py` plus a script and firmware that are missing) | Videos of 28 August; not in the logs |
| Return to launch | Only in the simulation node | **Not in any published log** |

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

There is no custom navigation code. The plan was to use a normal PX4 mission uploaded from
QGroundControl, then hand over to the landing node near the target. None of the twelve ULogs
contains MISSION or RTL mode, and the trajectory figure in the report
([Fig. 5.3](../figures/report/fig5-3_gps_trajectory_vs_setpoint.png)) is a position hold,
not a route. So I can't claim waypoint navigation was demonstrated.

What *is* missing to make the hand-over work: something has to notice that the mission has
reached the drop point and then start the landing node (or switch modes). No code for this
hand-over exists in the repository.

## Payload release

![Payload release sequence](../assets/diagrams/payload-release-sequence.svg)

The release chain has three parts:

1. **`hold_release.py`** (in this repo). When $h = z_{tag} - z \le 2$ m, it sets
   `release_triggered` and runs `python3 /home/axion/servo_release.py` in a background thread,
   with a 20 s timeout. It runs exactly once per flight. Running it in a thread keeps the 10 Hz
   setpoint loop and the OFFBOARD heartbeat going while the release script waits.
2. **`servo_release.py`** (missing). According to the comments in `hold_release.py`, it sends a
   command over USB serial and waits up to about 12 s for the reply `OK RETURNED`.
3. **ESP32 firmware** (missing). It drives the MG996R servo that opens the latch. From the reply
   text I assume it also returns the servo to its closed position, but I can't check that.

`hold_release.py` logs the script's exit code and output, so a failed release is visible in the ROS
log. It does **not** check that the payload actually fell. The report proposes servo-position or
weight sensing for that (FR4), but it was not built.

### What the videos show

![Payload container under the hexacopter, low over the marker](../assets/img/photos/payload-low-over-marker.webp)

On 28 August the aircraft flew with the blue payload container carried under the frame, above the
marker. Another clip shows the container on the ground beside the marker after the flight. Neither
video shows the moment of release, and nothing in the bags records the release command. So the
release is **shown on video, not verified in logs**.

### Hover-and-drop versus land-and-release

The report describes "land, then release". `hold_release.py` does something different: it holds
at 2 m and releases from the air. That fits what the field tests showed. Below about 1.5 m the
narrow camera loses the marker at even a 0.15 m offset (see
[landing maths, section 7](landing-math.md#7-why-the-marker-kept-leaving-the-image)). At 2 m the
marker stays in view, and the aircraft never has to touch down on uneven ground. The trade-off
is that the payload falls 2 m, so it has to survive the drop.

## Return to launch

PX4 has its own RTL mode. It climbs to `RTL_RETURN_ALT`, flies home and lands. The only code
that requests it is the **simulation** landing node: five seconds after it decides it has landed,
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
