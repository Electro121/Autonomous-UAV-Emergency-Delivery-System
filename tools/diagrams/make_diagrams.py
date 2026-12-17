#!/usr/bin/env python3
"""Draws the engineering diagrams in assets/diagrams/ (standard library only).

    python3 tools/diagrams/make_diagrams.py

Every box, topic name and number here comes from the code in ros2_ws/, the
flight data in data/ or the project report. If you change the code, change
the diagram here and re-run; don't edit the SVG files by hand.
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from svg import Svg, C  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "assets", "diagrams")
os.makedirs(OUT, exist_ok=True)


def save(svg, name):
    with open(os.path.join(OUT, name), "w") as f:
        f.write(svg.render())
    print("wrote", name)


# ---------------------------------------------------------------------------
# 1. System architecture (what runs where, and how the pieces talk)
# ---------------------------------------------------------------------------
def architecture():
    s = Svg(1360, 700, "System architecture: ground side, Raspberry Pi 5 companion computer, Pixhawk 6C flight controller and peripherals")
    # camera + sensors (top row)
    s.box(300, 22, 230, 56, "Pi Camera Module 3 (down)", "640 × 480 stream, 38° × 29° FOV")
    s.box(800, 22, 300, 56, "GNSS + compass (M9N, on mast)", "barometer and IMU on the Pixhawk")

    # Raspberry Pi group
    s.group(300, 104, 440, 420, "Raspberry Pi 5  (Ubuntu 24.04, ROS 2 Jazzy)", C["blue"])
    s.box(330, 138, 170, 56, "camera driver", "/camera/image_raw", "blue", dashed=True)
    s.box(330, 228, 170, 60, "aruco_detector.py", "OpenCV ArUco, pose", "blue")
    s.box(550, 228, 170, 60, "hold_release.py", "landing controller, 10 Hz", "blue")
    s.box(330, 330, 170, 56, "ros2 bag record", "MCAP on the Pi")
    s.box(550, 330, 170, 56, "MicroXRCEAgent", "serial ↔ DDS bridge")
    s.box(550, 432, 170, 60, "servo_release.py", "called once; not in repo", "amber", dashed=True)

    # Pixhawk group
    s.group(790, 104, 340, 420, "Pixhawk 6C  (PX4 v1.17.0)", C["ink"])
    s.box(810, 138, 300, 60, "EKF2 state estimator", "GNSS height reference, no rangefinder")
    s.box(810, 228, 300, 56, "uXRCE-DDS client", "publishes /fmu/out, listens on /fmu/in")
    s.box(810, 314, 300, 66, "Offboard → position → attitude → rate", "PX4 multicopter controllers\nand mixer (hexarotor x, airframe 6001)")
    s.box(810, 432, 140, 56, "ULog", "SD card")

    # bottom row
    s.box(550, 590, 170, 60, "ESP32 + MG996R", "servo-driven release", "amber", dashed=True)
    s.box(810, 590, 300, 60, "6 × 40 A ESC → 6 × BCUBE 3508", "380 KV motors, 12-inch propellers")

    # ground side
    s.box(28, 230, 230, 60, "Laptop", "SSH + tmux: start and stop nodes")
    s.box(1170, 228, 170, 60, "QGroundControl", "MAVLink over SiK radio")
    s.box(1170, 330, 170, 60, "RC transmitter", "safety pilot, always live")

    # edges
    s.line([(415, 78), (415, 138)], label="CSI", lx=425, ly=90, lanchor="start")
    s.line([(415, 194), (415, 228)])
    s.line([(500, 258), (550, 258)], C["blue"], label="/aruco/pose", lx=525, ly=244)
    s.line([(415, 288), (415, 330)], C["muted"], dashed=True, label="recorded", lx=425, ly=309, lanchor="start")
    s.line([(612, 288), (612, 330)], C["blue"])
    s.line([(658, 330), (658, 288)], C["blue"])
    s.label(668, 309, "setpoints / state", 11, "start", C["blue"])
    s.line([(720, 358), (760, 358), (760, 256), (810, 256)], C["blue"], both=True,
           label="UART (TELEM2)\nuXRCE-DDS", lx=768, ly=300, lanchor="start")
    s.line([(635, 288), (635, 302), (540, 302), (540, 462), (550, 462)], C["amber"], dashed=True)
    s.label(546, 405, "once, at hold\nheight", 11, "end", C["amber"])
    s.line([(635, 492), (635, 590)], C["amber"], dashed=True, label="USB serial", lx=645, ly=545, lanchor="start")
    s.line([(960, 78), (960, 138)])
    s.line([(960, 198), (960, 228)])
    s.line([(960, 284), (960, 314)], label="trajectory setpoints", lx=972, ly=299, lanchor="start")
    s.line([(870, 380), (870, 432)], C["muted"], dashed=True)
    s.line([(1040, 380), (1040, 590)], label="PWM × 6", lx=1050, ly=560, lanchor="start")
    s.line([(258, 260), (300, 260)], C["muted"], dashed=True, label="Wi-Fi", lx=279, ly=246)
    s.line([(1170, 258), (1130, 258)], C["muted"], dashed=True, both=True, label="radio", lx=1150, ly=244)
    s.line([(1170, 360), (1130, 360)], C["muted"], dashed=True, label="PPM", lx=1150, ly=346)

    # legend
    s.box(28, 600, 26, 18, "", kind="blue", r=3)
    s.text(62, 609, "ROS 2 node in ros2_ws/src/hexctl", 12, color=C["muted"])
    s.box(28, 630, 26, 18, "", kind="amber", r=3, dashed=True)
    s.text(62, 639, "part of the system whose code is not in this repository", 12, color=C["muted"])
    s.add(f'<path d="M28 668 L54 668" stroke="{C["muted"]}" stroke-width="1.3" stroke-dasharray="5 4"/>')
    s.text(62, 668, "wireless link, or a recording", 12, color=C["muted"])
    save(s, "system-architecture.svg")


# ---------------------------------------------------------------------------
# 2. Power and signal wiring
# ---------------------------------------------------------------------------
def wiring():
    s = Svg(1140, 660, "Power and signal wiring of the hexacopter")
    R = C["power"]
    s.box(40, 50, 210, 62, "6S LiPo, 10 000 mAh", "22.2 V nominal, 222 Wh")
    s.box(340, 50, 210, 62, "Power distribution board")
    s.box(660, 30, 190, 102, "6 × 40 A ESC")
    s.box(920, 30, 190, 102, "6 × BCUBE 3508", "380 KV, 12-inch props")
    s.box(340, 200, 210, 56, "PM02 power module", "voltage + current sense")
    s.box(40, 200, 210, 56, "5 V step-down converter", "onboard 5 V electronics")
    s.box(340, 330, 210, 120, "Pixhawk 6C", "PX4 v1.17.0")
    s.box(40, 330, 210, 90, "Raspberry Pi 5", "with heatsink and fan")
    s.box(40, 480, 210, 50, "Pi Camera Module 3")
    s.box(40, 570, 210, 56, "ESP32", "firmware not in repo", "amber", dashed=True)
    s.box(340, 570, 210, 56, "MG996R servo", "release latch", "amber", dashed=True)
    s.box(660, 300, 190, 56, "GNSS + compass (M9N)")
    s.box(660, 386, 190, 50, "SiK telemetry radio")
    s.box(660, 466, 190, 50, "RC receiver")

    # power (red)
    s.line([(250, 81), (340, 81)], R, width=2.2)
    s.line([(550, 81), (660, 81)], R, width=2.2, label="battery voltage", lx=605, ly=67, lcolor=R)
    s.line([(850, 81), (920, 81)], R, width=2.2, label="3-phase", lx=885, ly=67, lcolor=R)
    s.line([(445, 112), (445, 200)], R, width=1.6)
    s.line([(445, 256), (445, 330)], R, width=1.6, label="power + sense", lx=455, ly=293, lanchor="start", lcolor=R)
    s.line([(380, 112), (380, 160), (145, 160), (145, 200)], R, width=1.6)
    s.line([(145, 256), (145, 330)], R, width=1.6, label="5 V", lx=155, ly=293, lanchor="start", lcolor=R)

    # signals
    s.line([(250, 375), (340, 375)], C["blue"], both=True, label="UART (TELEM2)\nuXRCE-DDS", lx=295, ly=352, lcolor=C["blue"])
    s.line([(145, 420), (145, 480)], label="CSI", lx=155, ly=450, lanchor="start")
    s.line([(40, 400), (22, 400), (22, 598), (40, 598)], label="USB serial", lx=30, ly=550, lanchor="start")
    s.line([(250, 598), (340, 598)], label="PWM", lx=295, ly=584)
    s.line([(550, 420), (610, 420), (610, 160), (755, 160), (755, 132)], label="PWM × 6 (FMU outputs)", lx=620, ly=230, lanchor="start")
    s.line([(660, 328), (550, 345)], label="GPS port", lx=605, ly=322)
    s.line([(660, 411), (550, 405)], both=True, label="TELEM", lx=605, ly=396)
    s.line([(660, 491), (550, 435)], label="PPM", lx=600, ly=474)
    s.text(870, 318, "Drawn from the report's description\n(Section 1.3), not from a wiring\nphoto. The servo supply rail is not\ndocumented; check before reuse.", 11.5, "start", color=C["muted"], italic=True)
    s.add(f'<path d="M870 560 L900 560" stroke="{R}" stroke-width="2.2"/>')
    s.text(910, 560, "power", 12, color=C["muted"])
    s.add(f'<path d="M870 588 L900 588" stroke="{C["ink"]}" stroke-width="1.3"/>')
    s.text(910, 588, "signal", 12, color=C["muted"])
    s.add(f'<path d="M870 616 L900 616" stroke="{C["blue"]}" stroke-width="1.3"/>')
    s.text(910, 616, "companion ↔ autopilot data", 12, color=C["muted"])
    save(s, "power-and-signal-wiring.svg")


# ---------------------------------------------------------------------------
# 3. ROS 2 graph
# ---------------------------------------------------------------------------
def ros_graph():
    s = Svg(1140, 640, "ROS 2 node and topic graph on the Raspberry Pi")
    s.box(30, 60, 190, 60, "camera driver", "not in this repository", "blue", dashed=True)
    s.box(430, 60, 200, 60, "aruco_detector", "aruco_detector.py", "blue", mono_sub=True)
    s.box(850, 60, 230, 60, "tiny_debug_compressor", "aruco_compressed.py", "blue", mono_sub=True)
    s.box(430, 250, 200, 62, "aruco_landing_controller", "hold_release.py", "blue", mono_sub=True, title_size=13)
    s.box(430, 460, 200, 56, "MicroXRCEAgent")
    s.box(430, 570, 200, 50, "PX4 on the Pixhawk", kind="grey")
    s.box(850, 250, 230, 62, "servo_release.py", "subprocess, 20 s timeout", "amber", dashed=True)
    s.box(850, 460, 230, 56, "battery_monitor", "battery_monitor.py", "blue", mono_sub=True)

    s.line([(220, 90), (430, 90)], C["blue"], label="/camera/image_raw\n/camera/camera_info", lx=325, ly=68)
    s.line([(630, 90), (850, 90)], C["blue"], label="/aruco/debug_image", lx=740, ly=76)
    s.line([(965, 120), (965, 170)], C["blue"])
    s.label(965, 186, "/aruco/debug_image/compressed\n160 × 120, JPEG q15, 5 Hz, viewed on the laptop", 11, "middle", C["blue"])
    s.line([(530, 120), (530, 250)], C["blue"], label="/aruco/pose\nPoseStamped, camera frame", lx=540, ly=185, lanchor="start")
    s.line([(500, 460), (500, 312)], C["blue"])
    s.label(488, 386, "/fmu/out/vehicle_local_position_v1\n/fmu/out/vehicle_attitude\n/fmu/out/vehicle_status_v1", 11, "end", C["blue"])
    s.line([(560, 312), (560, 460)], C["blue"])
    s.label(572, 386, "/fmu/in/offboard_control_mode\n/fmu/in/trajectory_setpoint\n/fmu/in/vehicle_command", 11, "start", C["blue"])
    s.line([(530, 516), (530, 570)], both=True, label="serial (TELEM2)", lx=540, ly=543, lanchor="start")
    s.line([(630, 281), (850, 281)], C["amber"], dashed=True, label="run once at hold height", lx=740, ly=267, lcolor=C["amber"])
    s.line([(630, 488), (850, 488)], C["blue"], label="/fmu/out/battery_status", lx=740, ly=474)
    s.text(30, 300, "QoS on PX4 topics:\nbest effort, volatile, depth 1\n\nDetector publishes reliable,\ndepth 10; the controller\nsubscribes best effort, which\nis compatible.", 11.5, "start", color=C["muted"])
    s.text(30, 470, "ros2 bag record (MCAP) keeps\n/aruco/pose, /camera/camera_info\nand the /fmu/out topics.\nImages were not recorded.", 11.5, "start", color=C["muted"])
    save(s, "ros2-graph.svg")


# ---------------------------------------------------------------------------
# 4. Mission profile with evidence
# ---------------------------------------------------------------------------
def mission():
    s = Svg(1180, 470, "Planned delivery mission and how much of each phase is backed by data")
    g = 300  # ground line
    phases = [
        (40, 170, "1  SOS request", "phone app texts GPS\nposition to the base", "standalone app", "none"),
        (170, 320, "2  Take-off, climb", "arm, OFFBOARD,\nclimb to hold height", "flight logs", "logged"),
        (320, 500, "3  Fly to the target", "PX4 waypoint mission\nplanned in QGC", "field-tested", "video"),
        (500, 650, "4  Find the marker", "detector confirms it in\n3 frames in a row", "flight logs", "logged"),
        (650, 830, "5  Centre and step down", "0.5 m steps only while\nwithin 0.15 m", "flight logs", "logged"),
        (830, 980, "6  Hold 2 m, release", "servo opens the latch\nonce", "field-tested", "video"),
        (980, 1140, "7  Return to launch", "PX4 RTL mode", "simulation", "sim"),
    ]
    for x0, x1, t, sub, tag, kind in phases:
        s.add(f'<path d="M{x0} 40 L{x0} {g + 10}" stroke="{C["rule"]}" stroke-width="1" stroke-dasharray="2 4"/>')
        s.text((x0 + x1) / 2, 350, t, 13, "middle", 600)
        s.text((x0 + x1) / 2, 388, sub, 11.5, "middle", 400, C["muted"])
        w = 7.0 * len(tag) + 14
        s.tag((x0 + x1) / 2 - w / 2, 420, tag, kind)
    s.add(f'<path d="M1140 40 L1140 {g + 10}" stroke="{C["rule"]}" stroke-width="1" stroke-dasharray="2 4"/>')
    s.add(f'<path d="M30 {g} L1150 {g}" stroke="{C["ink"]}" stroke-width="1.5"/>')
    # altitude profile
    pts = [(120, g), (200, 120), (320, 110), (500, 110), (560, 150), (650, 150),
           (690, 150), (700, 175), (740, 175), (750, 200), (790, 200), (800, 225), (830, 225),
           (980, 225), (1010, 110), (1100, 110), (1120, g)]
    d = "M " + " L ".join(f"{x} {y}" for x, y in pts)
    s.add(f'<path d="{d}" fill="none" stroke="{C["blue"]}" stroke-width="2.4" stroke-linejoin="round"/>')
    # home pad and marker
    s.add(f'<rect x="100" y="{g - 6}" width="40" height="6" fill="{C["ink"]}"/>')
    s.text(120, g + 18, "home", 11, "middle", 400, C["muted"])
    s.add(f'<rect x="880" y="{g - 6}" width="50" height="6" fill="{C["ink"]}"/>')
    s.text(905, g + 18, "marker", 11, "middle", 400, C["muted"])
    # payload drop
    s.add(f'<path d="M905 232 L905 {g - 12}" stroke="{C["amber"]}" stroke-width="1.6" stroke-dasharray="4 4" marker-end="url(#ah-a)"/>')
    s.label(912, 262, "payload", 11, "start", C["amber"])
    s.label(260, 98, "hold height = home − 5 m", 11, "middle", C["blue"])
    s.label(905, 212, "2 m above marker", 11, "middle", C["blue"])
    s.label(740, 130, "0.5 m steps", 11, "middle", C["blue"])
    s.text(40, 24, "Height profile is schematic, not to scale.", 11.5, "start", color=C["muted"], italic=True)
    save(s, "mission-profile.svg")


# ---------------------------------------------------------------------------
# 5. Landing controller logic (hold_release.py, one timer tick)
# ---------------------------------------------------------------------------
def landing_logic():
    s = Svg(1120, 1050, "Decision logic of hold_release.py for one 10 Hz timer tick")
    cx = 560
    s.box(cx - 170, 20, 340, 50, "Timer tick, every 0.1 s", kind="grey")
    s.diamond(cx, 125, 330, 74, "PX4 position and attitude valid?")
    s.box(870, 100, 220, 50, "Wait. Publish nothing.", kind="grey")
    s.box(cx - 220, 190, 440, 66, "First valid tick only: latch home = current position,",
          "hold_z = home_z − 5 m  (5 m above take-off point)")
    s.box(cx - 220, 280, 440, 66, "Publish OffboardControlMode heartbeat",
          "send ARM at tick 10 and OFFBOARD mode at tick 20")
    s.diamond(cx, 395, 230, 64, "Already holding?")
    s.box(870, 370, 220, 50, "Stop. Heartbeat only.", kind="grey")
    s.diamond(cx, 490, 300, 70, "Marker pose newer than 0.5 s?")

    # left branch: marker visible
    s.box(40, 560, 400, 66, "Marker in local NED:", "p_tag = p + R(q) (R_oc t + c)", "blue", mono_sub=True)
    s.box(40, 650, 400, 66, "Horizontal step toward the tag:", "x_sp = x + clamp(0.7 e_x, ±0.8 m),  same for y", "blue", mono_sub=True)
    s.diamond(240, 770, 230, 64, "d < 0.15 m ?")
    s.box(40, 830, 190, 66, "Step down:", "z_sp = min(z + 0.5,\n         z_tag − 2)", "green", mono_sub=True)
    s.box(250, 830, 190, 66, "Centre first:", "z_sp = hold_z", "amber", mono_sub=True)

    # right branch: marker not visible
    s.diamond(840, 570, 310, 70, "Last tag fix younger than 2 s?")
    s.box(640, 640, 190, 92, "Steer to last fix", "descend 0.5 m if more\nthan 2 m above it,\nelse hold_z")
    s.diamond(970, 690, 230, 64, "Tag ever seen?")
    s.box(825, 760, 130, 66, "Hold current\nposition", kind="plain", title_size=12.5)
    s.box(1000, 760, 110, 66, "Hold home\nat hold_z", kind="plain", title_size=12.5)

    s.diamond(cx, 945, 300, 70, "z_tag − z ≤ 2 m ?")
    s.box(870, 920, 230, 62, "is_holding = true", "start servo release (once)", "amber")
    s.box(40, 925, 300, 52, "Publish TrajectorySetpoint (x_sp, y_sp, z_sp)", title_size=12.5)

    # edges
    s.line([(cx, 70), (cx, 88)])
    s.line([(cx + 165, 125), (870, 125)], label="no", lx=800, ly=113)
    s.line([(cx, 162), (cx, 190)], label="yes", lx=cx + 22, ly=176)
    s.line([(cx, 256), (cx, 280)])
    s.line([(cx, 346), (cx, 363)])
    s.line([(cx + 115, 395), (870, 395)], label="yes", lx=800, ly=383)
    s.line([(cx, 427), (cx, 455)], label="no", lx=cx + 18, ly=441)
    s.line([(cx - 150, 490), (240, 490), (240, 560)], label="yes", lx=330, ly=478)
    s.line([(cx + 150, 490), (840, 490), (840, 535)], label="no", lx=790, ly=478)
    s.line([(240, 626), (240, 650)])
    s.line([(240, 716), (240, 738)])
    s.line([(125, 770), (135, 770), (135, 830)], label="yes", lx=110, ly=800)
    s.line([(355, 770), (345, 770), (345, 830)], label="no", lx=370, ly=800)
    s.line([(840, 605), (840, 620), (735, 620), (735, 640)], label="yes", lx=780, ly=608)
    s.line([(995, 570), (1060, 570), (1060, 625), (970, 625), (970, 658)], label="no", lx=1075, ly=598, lanchor="start")
    s.line([(970, 722), (970, 740), (890, 740), (890, 760)], label="yes", lx=930, ly=752)
    s.line([(1085, 690), (1098, 690), (1098, 760)], label="no", lx=1104, ly=720, lanchor="start")
    # merges into final check
    for x0, y0 in ((135, 896), (345, 896)):
        s.line([(x0, y0), (x0, 905), (cx - 10, 905), (cx - 10, 912)], arrow=False)
    s.line([(cx - 10, 905), (cx - 10, 911)])
    for x0, y0 in ((735, 732), (890, 826), (1055, 826)):
        s.line([(x0, y0), (x0, 880), (cx + 10, 880), (cx + 10, 912)], arrow=(x0 == 735))
    s.line([(cx + 150, 945), (870, 945)], label="yes", lx=800, ly=933)
    s.line([(cx - 150, 945), (340, 951)], label="no", lx=370, ly=933)
    s.text(40, 1020, "R_oc maps the camera optical frame to the body frame; c = [0, 0, −0.1] m is the fixed camera offset in the code; "
           "e = p_tag − p, d = |e| in the horizontal plane.", 11.5, "start", color=C["muted"])
    save(s, "landing-logic.svg")


# ---------------------------------------------------------------------------
# 6. Coordinate frames
# ---------------------------------------------------------------------------
def axis(s, x, y, dx, dy, label, color=None, lpos=1.18):
    color = color or C["ink"]
    mid = {C["ink"]: "k", C["blue"]: "b", C["power"]: "r", C["green"]: "g"}.get(color, "k")
    s.add(f'<path d="M{x} {y} L{x + dx} {y + dy}" stroke="{color}" stroke-width="2" marker-end="url(#ah-{mid})"/>')
    s.text(x + dx * lpos, y + dy * lpos, label, 13, "middle", 600, color)


def frames():
    s = Svg(1200, 560, "Coordinate frames used by the landing controller")
    # panel A: image / optical frame
    s.text(40, 30, "A.  Camera optical frame (OpenCV)", 14, "start", 600)
    s.add(f'<rect x="40" y="60" width="320" height="240" fill="{C["fill"]}" stroke="{C["ink"]}" stroke-width="1.3"/>')
    s.text(200, 316, "image, 640 × 480 px", 11.5, "middle", 400, C["muted"])
    ox, oy = 200, 180
    axis(s, ox, oy, 80, 0, "x_c", C["power"])
    axis(s, ox, oy, 0, 80, "y_c", C["green"])
    s.add(f'<circle cx="{ox}" cy="{oy}" r="7" fill="none" stroke="{C["blue"]}" stroke-width="2"/>'
          f'<path d="M{ox-5} {oy-5} L{ox+5} {oy+5} M{ox+5} {oy-5} L{ox-5} {oy+5}" stroke="{C["blue"]}" stroke-width="2"/>')
    s.text(ox - 34, oy - 16, "z_c", 13, "middle", 600, C["blue"])
    s.text(ox - 34, oy + 2, "(into scene)", 10.5, "middle", 400, C["blue"])
    # marker in image
    mx, my = 262, 110
    s.add(f'<rect x="{mx}" y="{my}" width="44" height="44" fill="#fff" stroke="{C["ink"]}" stroke-width="1.2" transform="rotate(12 {mx+22} {my+22})"/>'
          f'<rect x="{mx+10}" y="{my+10}" width="24" height="24" fill="{C["ink"]}" transform="rotate(12 {mx+22} {my+22})"/>')
    s.text(200, 360, "tvec t = (x_c, y_c, z_c) from\nestimatePoseSingleMarkers.\nz_c is the range along the lens axis.", 12, "middle", 400, C["muted"])
    s.text(200, 430, "Image top points to the nose", 12, "middle", 600, C["ink"])
    s.text(200, 452, "(mount found by self-calibration: 'rot0')", 11, "middle", 400, C["muted"])

    # panel B: body FRD from above
    s.text(430, 30, "B.  Body frame, FRD (seen from above)", 14, "start", 600)
    bx, by = 600, 190
    for k in range(6):
        a = math.radians(30 + 60 * k)
        ex, ey = bx + 95 * math.cos(a), by + 95 * math.sin(a)
        s.add(f'<path d="M{bx} {by} L{ex:.1f} {ey:.1f}" stroke="{C["muted"]}" stroke-width="4" stroke-linecap="round"/>'
              f'<circle cx="{ex:.1f}" cy="{ey:.1f}" r="22" fill="none" stroke="{C["rule"]}" stroke-width="1.4"/>')
    s.add(f'<circle cx="{bx}" cy="{by}" r="26" fill="{C["paper"]}" stroke="{C["ink"]}" stroke-width="1.5"/>')
    axis(s, bx, by, 0, -90, "x_b  forward", C["power"], 1.22)
    axis(s, bx, by, 90, 0, "y_b  right", C["green"], 1.55)
    s.text(bx - 66, by - 14, "z_b down", 12.5, "middle", 600, C["blue"])
    s.text(bx - 66, by + 2, "(into page)", 10.5, "middle", 400, C["blue"])
    s.text(600, 330, "p_body = R_oc · t + c", 14, "middle", 600, C["blue"])
    s.text(600, 360, "x_b = −y_c,   y_b = x_c,   z_b = z_c", 12.5, "middle", 400, C["ink"])
    s.text(600, 392, "c = [0, 0, −0.1] m  (constant in the code)", 11.5, "middle", 400, C["muted"])

    # panel C: local NED, side view
    s.text(820, 30, "C.  Local NED frame (side view)", 14, "start", 600)
    gy = 400
    s.add(f'<path d="M820 {gy} L1170 {gy}" stroke="{C["ink"]}" stroke-width="1.5"/>')
    s.add(f'<rect x="1040" y="{gy-5}" width="60" height="5" fill="{C["ink"]}"/>')
    s.text(1070, gy + 18, "marker", 11, "middle", 400, C["muted"])
    dx_, dy_ = 930, 150
    tilt = -8
    s.add(f'<g transform="rotate({tilt} {dx_} {dy_})"><rect x="{dx_-60}" y="{dy_-5}" width="120" height="10" rx="3" fill="{C["ink"]}"/>'
          f'<rect x="{dx_-8}" y="{dy_+5}" width="16" height="12" fill="{C["muted"]}"/></g>')
    s.add(f'<path d="M{dx_} {dy_+14} L1070 {gy-6}" stroke="{C["blue"]}" stroke-width="2" stroke-dasharray="6 4" marker-end="url(#ah-b)"/>')
    s.label(1030, 260, "R(q) · p_body", 12.5, "start", C["blue"])
    axis(s, 840, 80, 70, 0, "North (x)", C["power"], 1.6)
    axis(s, 840, 80, 0, 70, "Down (z)", C["blue"], 1.35)
    s.text(dx_ - 10, dy_ - 30, "p = (x, y, z) from EKF2", 12, "middle", 600)
    s.label(1000, 150, "tilt θ", 11, "start", C["muted"])
    s.text(995, 470, "p_tag = p + R(q) · p_body", 14, "middle", 600, C["blue"])
    s.text(995, 498, "R(q): body FRD → NED, from /fmu/out/vehicle_attitude", 11.5, "middle", 400, C["muted"])
    s.text(995, 520, "z grows downward, so 'up' means more negative z", 11.5, "middle", 400, C["muted"])
    save(s, "coordinate-frames.svg")


# ---------------------------------------------------------------------------
# 7. Camera footprint and why the marker leaves the image
# ---------------------------------------------------------------------------
def camera_geometry():
    s = Svg(1160, 540, "Camera footprint geometry and the condition for the marker to stay fully in view")
    cx, cy, gy = 330, 90, 440
    phi = math.radians(28.83 / 2)
    h = gy - cy
    half = h * math.tan(phi) * 1.0
    # FOV
    s.add(f'<path d="M{cx} {cy} L{cx-half:.1f} {gy} L{cx+half:.1f} {gy} Z" fill="{C["blue_fill"]}" stroke="{C["blue"]}" stroke-width="1.2"/>')
    s.add(f'<path d="M{cx} {cy} L{cx} {gy}" stroke="{C["blue"]}" stroke-width="1" stroke-dasharray="4 4"/>')
    s.add(f'<path d="M60 {gy} L640 {gy}" stroke="{C["ink"]}" stroke-width="1.5"/>')
    s.add(f'<rect x="{cx-28}" y="{cy-18}" width="56" height="14" rx="3" fill="{C["ink"]}"/>'
          f'<rect x="{cx-8}" y="{cy-4}" width="16" height="8" fill="{C["muted"]}"/>')
    s.text(cx, cy - 34, "camera", 12, "middle", 600)
    # marker offset d
    d = 62
    S = 44
    s.add(f'<rect x="{cx+d-S/2}" y="{gy-6}" width="{S}" height="6" fill="{C["ink"]}"/>')
    s.line([(cx, gy + 26), (cx + d, gy + 26)], C["ink"], both=True)
    s.text(cx + d / 2, gy + 44, "d", 13, "middle", 600)
    s.line([(cx + d - S / 2, gy + 60), (cx + d + S / 2, gy + 60)], C["ink"], both=True)
    s.text(cx + d, gy + 78, "S = 0.5 m", 12, "middle", 600)
    s.line([(cx + half, gy + 26), (cx + half + 0.01, gy + 26)], arrow=False)
    s.line([(cx - half, gy - 30), (cx + half, gy - 30)], C["blue"], both=True)
    s.label(cx, gy - 44, "footprint = 2 h tan(φ)", 12, "middle", C["blue"])
    s.line([(cx - half - 40, cy), (cx - half - 40, gy)], C["ink"], both=True)
    s.text(cx - half - 54, (cy + gy) / 2, "h", 14, "middle", 600)
    s.add(f'<path d="M{cx} {cy+60} A 60 60 0 0 1 {cx + 60*math.sin(phi):.1f} {cy + 60*math.cos(phi):.1f}" fill="none" stroke="{C["blue"]}" stroke-width="1.2"/>')
    s.text(cx + 22, cy + 76, "φ", 13, "middle", 600, C["blue"])
    s.text(60, 22, "Side view along the narrow (vertical) image axis", 13, "start", 600)

    # right: numbers
    x0 = 700
    s.text(x0, 60, "Camera Module 3, 640 × 480 stream (from /camera/camera_info)", 13, "start", 600)
    rows = [
        ("image", "640 × 480 px,  f_x ≈ 930 px,  f_y ≈ 934 px"),
        ("field of view", "2 atan(640 / 2f_x) = 38.0°,   2 atan(480 / 2f_y) = 28.8°"),
        ("footprint at 3.7 m", "2.55 m × 1.90 m"),
        ("marker size in image", "f_x · S / h = 930 · 0.5 / 3.7 ≈ 126 px"),
    ]
    for i, (k, v) in enumerate(rows):
        s.text(x0, 96 + 28 * i, k, 12, "start", 600, C["muted"])
        s.text(x0 + 150, 96 + 28 * i, v, 12, "start", 400)
    s.text(x0, 238, "Marker stays fully in view while", 13, "start", 600)
    s.text(x0 + 20, 272, "|d| + (S/2)(|cos ψ| + |sin ψ|)  ≤  h · tan φ", 14, "start", 500, C["blue"], mono=True)
    s.text(x0, 310, "ψ is the marker's rotation in the image. Solving for h gives\n"
           "the lowest height at which a given offset is still safe:", 12, "start", 400, C["muted"])
    s.text(x0 + 20, 352, "h_min = ( |d| + (S/2)(|cos ψ| + |sin ψ|) ) / tan φ", 14, "start", 500, C["blue"], mono=True)
    s.text(x0, 400, "Example from flight A at t = 317 s: d = 0.61 m, ψ = 15.5°", 12, "start", 400)
    s.text(x0, 424, "→  h_min = (0.61 + 0.31) / tan 14.4° = 3.57 m.", 12, "start", 400)
    s.text(x0, 448, "The camera was 3.56 m from the marker, and tracking was lost.", 12, "start", 400)
    s.text(x0, 492, "Tilt shifts the footprint by about h · tan θ: at 3.8 m and 4.5°\n"
           "of pitch that is 0.30 m, more than the 0.15 m centring window.", 12, "start", 400, C["muted"])
    save(s, "camera-geometry.svg")


# ---------------------------------------------------------------------------
# 8. Payload release sequence
# ---------------------------------------------------------------------------
def payload():
    s = Svg(1140, 520, "Payload release sequence from the landing controller to the servo")
    cols = [(120, "hold_release.py", "timer, 10 Hz", "blue", False),
            (360, "release thread", "threading.Thread", "blue", False),
            (600, "servo_release.py", "not in repo", "amber", True),
            (840, "ESP32", "firmware not in repo", "amber", True),
            (1040, "MG996R servo", "latch", "amber", True)]
    for x, t, sub, kind, dash in cols:
        w = 180 if x < 1000 else 160
        s.box(x - w / 2, 20, w, 56, t, sub, kind, dashed=dash, mono_sub=False)
        s.add(f'<path d="M{x} 76 L{x} 490" stroke="{C["rule"]}" stroke-width="1.3" stroke-dasharray="4 4"/>')
    # activation bars
    s.add(f'<rect x="113" y="100" width="14" height="380" fill="{C["blue_fill"]}" stroke="{C["blue"]}"/>')
    s.add(f'<rect x="353" y="150" width="14" height="300" fill="{C["blue_fill"]}" stroke="{C["blue"]}"/>')
    s.add(f'<rect x="593" y="185" width="14" height="230" fill="{C["amber_fill"]}" stroke="{C["amber"]}" stroke-dasharray="3 3"/>')
    s.label(140, 116, "height above marker ≤ 2 m → is_holding = true", 11.5, "start", C["ink"])
    s.line([(127, 150), (353, 150)], C["blue"], label="release_triggered was false: set it, start thread", lx=240, ly=138)
    s.line([(367, 185), (593, 185)], label="subprocess.run(['python3', servo_release.py], timeout = 20 s)", lx=480, ly=172, lsize=10.5)
    s.line([(607, 230), (833, 230)], C["amber"], dashed=True, label="release command over serial", lx=720, ly=218)
    s.line([(847, 270), (1033, 270)], C["amber"], dashed=True, label="PWM: rotate latch", lx=940, ly=258)
    s.line([(833, 320), (607, 320)], C["amber"], dashed=True, label="'OK RETURNED'  (script waits up to ~12 s)", lx=720, ly=308)
    s.line([(593, 415), (367, 415)], label="exit code + stdout, logged by the node", lx=480, ly=403)
    s.label(140, 300, "keeps publishing the\nOffboardControlMode\nheartbeat; no new\nsetpoints, so PX4 holds\nthe last one", 11.5, "start", C["muted"])
    s.text(40, 505, "Dashed parts come from comments in hold_release.py; the script and firmware themselves were not in the files I published.", 11.5, "start", color=C["muted"], italic=True)
    save(s, "payload-release-sequence.svg")


if __name__ == "__main__":
    architecture()
    wiring()
    ros_graph()
    mission()
    landing_logic()
    frames()
    camera_geometry()
    payload()
