# Landing maths: from pixels to a position setpoint

This page goes through what the code does, step by step, from a camera frame to the position
setpoint sent to PX4. Every equation here matches a line in
[`aruco_detector.py`](../ros2_ws/src/hexctl/scripts/aruco_detector.py) or
[`hold_release.py`](../ros2_ws/src/hexctl/scripts/hold_release.py), or in the offline analysis
scripts in [`analysis/scripts`](../analysis/scripts). I name the source each time. Section 6 gives
an idealised convergence argument and section 8 a timing check; both are labelled as my own analysis.

![ArUco detector → landing controller → PX4 data flow](../assets/diagrams/ros2-graph.svg)

## 1. Finding the marker in the image

The detector converts each frame to greyscale and calls OpenCV's ArUco detector with the
`DICT_4X4_50` dictionary. That dictionary has 50 markers of 4 × 4 bits. A small dictionary
helps here: the code words are far apart, so a random pattern on the ground is unlikely to be
read as a valid marker. The detector parameters set in the code are:

| Parameter | Value | What it does |
|---|---|---|
| `errorCorrectionRate` | 0.3 | Allows fewer bit corrections than the default (0.6), which means fewer false IDs |
| `minMarkerPerimeterRate` | 0.05 | Ignores candidates whose perimeter is under 5 % of the image size |
| `polygonalApproxAccuracyRate` | 0.03 | Tolerance used when fitting a quadrilateral to a contour |
| `cornerRefinementMethod` | `CORNER_REFINE_SUBPIX` | Sub-pixel corner positions, which make the pose estimate steadier |

Two extra filters are applied after OpenCV:

1. **Plausibility.** A detection is rejected if its depth is $z \le 0$ or $z > 100$ m.
2. **Persistence.** A marker ID must be seen in **3 consecutive frames** before its pose is
   published. The counter for an ID goes back to zero in any frame where that ID is not seen.

At the 26–30 detections per second seen in the bags, the persistence filter adds roughly 0.1 s of
delay. In exchange, a single-frame false detection never reaches the controller.

## 2. Marker pose from four corners

The camera is modelled as a pinhole camera with lens distortion. A point
$\mathbf{X}_c = (X, Y, Z)$ in the camera's optical frame projects to pixel $(u, v)$ as

$$
s\begin{bmatrix}u\\ v\\ 1\end{bmatrix} = K\,\mathbf{X}_c,
\qquad
K = \begin{bmatrix} f_x & 0 & c_x\\ 0 & f_y & c_y\\ 0 & 0 & 1\end{bmatrix}
$$

followed by the usual radial/tangential distortion model with coefficients
$(k_1, k_2, p_1, p_2, k_3)$. The detector reads $K$ and the distortion coefficients from
`/camera/camera_info`. For the camera that flew, the logged values were
$f_x = 930.2$, $f_y = 933.7$ px for a 640 × 480 image, with distortion
$(0.060, -0.081, -0.0019, -0.0024, 0)$.

The four marker corners are known in the marker's own frame. With side length $S = 0.5$ m they are
$(\pm S/2, \pm S/2, 0)$. `cv2.aruco.estimatePoseSingleMarkers` solves the
perspective-n-point problem for those four points. It finds the rotation $R_{cm}$ and translation
$\mathbf{t}$ that best reproject the corners onto the detected pixel corners:

$$
\min_{R_{cm},\,\mathbf{t}} \sum_{i=1}^{4} \left\| \mathbf{u}_i - \pi\!\left(K, \mathbf{d},\; R_{cm}\mathbf{X}_{m,i} + \mathbf{t}\right) \right\|^2
$$

The rotation comes back as a Rodrigues vector $\mathbf{r}$, with angle $\theta = \|\mathbf{r}\|$ and
axis $\mathbf{k} = \mathbf{r}/\theta$:

$$
R_{cm} = I + \sin\theta\,[\mathbf{k}]_\times + (1-\cos\theta)\,[\mathbf{k}]_\times^2
$$

The detector converts $R_{cm}$ to a quaternion for the `PoseStamped` message. **The landing
controller only uses the translation** $\mathbf{t} = (t_x, t_y, t_z)$, the marker centre in the
camera optical frame: $x$ right, $y$ down, $z$ out of the lens.

A quick way to sanity-check $t_z$: the marker's width in pixels is about

$$
w_{px} \approx \frac{f_x\,S}{t_z}
$$

In flight A, at $t_z = 3.56$ m the marker was $930 \times 0.5 / 3.56 \approx 130$ px wide, which is
what the image showed.

## 3. Camera frame → body frame → NED

![Camera optical frame, body FRD frame and local NED frame](../assets/diagrams/coordinate-frames.svg)

PX4 works in a local **NED** frame (north, east, down), and its attitude quaternion describes the
**body FRD** frame (forward, right, down). The camera points straight down. Its image "up"
direction points to the front of the aircraft. That gives the fixed rotation used in
`get_tag_world()`:

$$
R_{bc} = \begin{bmatrix} 0 & -1 & 0\\ 1 & 0 & 0\\ 0 & 0 & 1\end{bmatrix}
\quad\Rightarrow\quad
x_b = -t_y,\;\; y_b = t_x,\;\; z_b = t_z
$$

So a marker that appears above the image centre ($t_y < 0$) is in front of the aircraft. Then a
fixed camera offset $\mathbf{c} = (0, 0, -0.1)$ m is added, which puts the camera 10 cm above
the body origin in FRD. I never measured the real lever arm. At 2–10 m range a 10 cm vertical
offset changes the height estimate slightly and barely changes the horizontal estimate.

I checked this mount rotation from the data rather than trusting it. The marker on the ground
does not move, so its estimated NED position should stay still while the aircraft moves.
I tried all eight possible 90° rotations and mirrorings of the camera. `rot0` (the matrix above)
gave the smallest scatter in both bags (0.47 m and 0.34 m; the next best mounts gave 0.57 m and 0.47 m).
See `self_calibration` in [`data/derived/bag1849_results.json`](../data/derived/bag1849_results.json).

### Body → NED with the attitude quaternion

PX4's `vehicle_attitude.q` is a Hamilton quaternion $q = (w, x, y, z)$ that rotates body FRD
vectors into NED. The code builds the matrix directly:

$$
R(q) = \begin{bmatrix}
1-2(y^2+z^2) & 2(xy-wz) & 2(xz+wy)\\
2(xy+wz) & 1-2(x^2+z^2) & 2(yz-wx)\\
2(xz-wy) & 2(yz+wx) & 1-2(x^2+y^2)
\end{bmatrix}
$$

and the marker position in NED is

$$
\boxed{\;\mathbf{p}_{tag} = \mathbf{p} + R(q)\left(R_{bc}\,\mathbf{t} + \mathbf{c}\right)\;}
$$

where $\mathbf{p} = (x, y, z)$ is the vehicle position from `vehicle_local_position`.

### Why the attitude term matters

A multirotor tilts to move or to hold against wind. If the frame is pitched by $\theta$, a camera
fixed to it looks at a point $h\tan\theta$ away from the point directly below. Without the
$R(q)$ term, that tilt would look like the marker moving.

In log 53 the mean pitch during the hold was $-4.5°$. At 3.8 m that shifts the camera's view by
$3.8 \tan 4.5° = 0.30$ m. The same effect is why, in the final hold of flight A, the raw camera-frame offset
(0.13–0.37 m, mean 0.22 m) and the attitude-corrected offset (mean 0.40 m) are different numbers.
The corrected one is the real horizontal distance between the aircraft and the marker.

## 4. Horizontal error

In NED, the horizontal error and its size are

$$
\mathbf{e} = \begin{bmatrix} x_{tag} - x\\ y_{tag} - y \end{bmatrix},
\qquad d = \|\mathbf{e}\| = \sqrt{e_x^2 + e_y^2}
$$

$d$ is the number reported as "offset" in the field tests and in the figures. The vertical
distance from the aircraft down to the marker is $h = z_{tag} - z$ (positive, because NED
$z$ points down).

## 5. The control law

The loop runs at 10 Hz ($T = 0.1$ s). Each tick it computes a step towards the marker,
clamped on each axis, and adds it to the **current** position:

$$
\Delta_i = \operatorname{clamp}\!\left(k_p\, e_i,\; \pm \Delta_{max}\right),
\qquad
\mathbf{p}^{sp}_{xy} = \mathbf{p}_{xy} + \boldsymbol{\Delta},
\qquad k_p = 0.7,\;\; \Delta_{max} = 0.8\text{ m}
$$

The clamp is per axis, so the largest diagonal step is $0.8\sqrt{2} \approx 1.13$ m.

The vertical setpoint depends on whether the aircraft is centred:

$$
z^{sp} =
\begin{cases}
\min\!\left(z + 0.5,\;\; z_{tag} - 2\right) & d < 0.15\text{ m} \quad\text{(descend 0.5 m, never below 2 m above the marker)}\\[4pt]
z_{home} - 5 & \text{otherwise} \quad\text{(go back to 5 m above take-off)}
\end{cases}
$$

The yaw setpoint is NaN, which tells PX4 to keep its current heading.

![Landing controller decision logic](../assets/diagrams/landing-logic.svg)

### A side effect: the altitude setpoint flips back and forth

Because $z^{sp}$ jumps between "0.5 m lower" and "the hold height" depending on one threshold, an
aircraft that sits around $d \approx 0.15$ m gets a setpoint that flips every few ticks. You can
see this in the console capture from flight A
([Fig. S1](../figures/paper/FigS1_flown_node_console.png)):

```text
TRACKING | Drone (-2.57,-0.85,-7.31) Tag (-2.61,-0.74) dist=0.11m Step (-0.03,0.07) target_z=-6.81
TRACKING | Drone (-2.58,-0.85,-7.31) Tag (-2.69,-0.88) dist=0.11m Step (-0.07,-0.02) target_z=-6.81
TRACKING | Drone (-2.59,-0.84,-7.30) Tag (-2.82,-0.94) dist=0.25m Step (-0.16,-0.07) target_z=-7.35
TRACKING | Drone (-2.60,-0.84,-7.28) Tag (-2.71,-0.51) dist=0.35m Step (-0.08,0.23) target_z=-7.35
```

When centred, the target is $z + 0.5$ (−6.81). One tick later the offset is 0.25 m and the target
goes back up to the hold height (−7.35). The net result is that the aircraft hardly descends. In
the final 27 s of flight A the mean descent rate was 0.05 m/s. A fix would be hysteresis (start
descending below 0.15 m, stop only above, say, 0.3 m) or holding the current altitude instead of
climbing back when off-centre.

### Why it was written like this

- **The setpoint is re-anchored to the current position every tick.** This avoids building up a
  large error if the marker estimate jumps. A wrong detection can move the setpoint at most
  0.8 m per axis in one tick.
- **The aircraft centres first and descends second.** The camera's field of view is narrow
  (section 7), so descending while off-centre is the fastest way to lose the marker.
- **It stops at 2 m.** It does not land. At 2 m the marker still fits in the image with some
  margin, and the payload can be released from there.

## 6. What the gain means (idealised)

*This section is my own analysis, not something the code computes.*

Suppose PX4 reached each setpoint exactly within one tick, the marker estimate had no noise, and
the step was not clamped. Then the error would shrink geometrically:

$$
e_{k+1} = e_k - k_p e_k = (1-k_p)\,e_k = 0.3\,e_k
$$

From 1 m off-centre, that is under 0.15 m after two ticks (0.3 m, then 0.09 m). Real flight is
far from this. PX4's position controller needs much longer than 0.1 s to move the aircraft. So in
practice the setpoint acts more like a "carrot" kept about $0.7d$ ahead of the aircraft, and
PX4's own velocity and acceleration limits decide how fast it actually moves. The field data in
[field tests](field-tests.md) show the real result: in OFFBOARD the attitude-corrected offset
stayed within 0.15 m only about 15 % of the time.

## 7. Why the marker kept leaving the image

![Camera footprint and the minimum height to keep the marker in view](../assets/diagrams/camera-geometry.svg)

The camera's field of view comes straight from the intrinsics:

$$
\text{HFOV} = 2\arctan\frac{W}{2f_x} = 2\arctan\frac{640}{2 \times 930.2} = 38.0°,
\qquad
\text{VFOV} = 2\arctan\frac{H}{2f_y} = 28.8°
$$

At height $h$ the ground footprint is $2h\tan(\text{HFOV}/2) \times 2h\tan(\text{VFOV}/2)$, which is
$0.69h \times 0.51h$. At the 2 m hold height that is only 1.38 m × 1.03 m, for a 0.5 m marker.

For the whole marker to stay in the image, its far edge has to stay inside the narrow (vertical)
half-angle. Let $d_c$ be the marker's lateral offset in the camera frame and $\psi$ its rotation in
the image. The marker's half-extent along an image axis is then $\tfrac{S}{2}(|\cos\psi| + |\sin\psi|)$.
The minimum height that keeps it fully visible is

$$
h_{min} = \frac{d_c + \frac{S}{2}\left(|\cos\psi| + |\sin\psi|\right)}{\tan(\text{VFOV}/2)}
$$

This is the formula used for the `h_min_*` fields in
[`bag_analysis.py`](../analysis/scripts/bag_analysis.py). Using the vertical half-angle in both
directions makes it slightly conservative. Some values:

| Offset $d_c$ | $\psi = 0°$ | $\psi = 45°$ |
|---:|---:|---:|
| 0.00 m | 0.97 m | 1.38 m |
| 0.15 m | 1.56 m | 1.96 m |
| 0.30 m | 2.14 m | 2.54 m |
| 0.50 m | 2.92 m | 3.32 m |

So the 2 m hold only works if the aircraft is within about 0.25 m of the marker and the marker is
roughly square to the image. The logs agree. In flight A at $t = 317$ s, the range was 3.56 m,
$d_c = 0.61$ m and $\psi = 15.5°$, which gives $h_{min} = 3.57$ m. The marker was right at the
limit, a corner was 8.9 px from the image edge, and tracking dropped out. Every low-altitude loss
I found looks like this, with a corner within about 10 px of the edge. The figure
[Fig. 11](../figures/paper/Fig11_tracking_loss.png) shows them.

A wider effective field of view would fix most of this. For example, doubling the horizontal
field of view roughly doubles the footprint at the same height and halves $h_{min}$.

## 8. Timing and stale data

The controller keeps two timeouts, both measured on the Pi's own clock when a pose message arrives:

| Condition | What the controller does |
|---|---|
| Last detection < 0.5 s ago | Normal tracking (section 5) |
| 0.5–2 s ago, last known position available | Keeps steering to the last known marker position. If more than 2 m above it, it keeps descending 0.5 m per tick, **without** checking centring |
| More than 2 s ago | Holds the current position: no descent, no return home |
| Marker never seen | Holds at the home position, 5 m above take-off |

The 0.5–2 s branch can descend "blind". That is a weakness worth knowing about if you reuse the code.

**Image timing (my analysis).** In both bags the image header stamps are 1.013 s
(standard deviation 3 ms) behind the time the bag recorded them. When I fitted the time offset
that makes the static marker stay most still, I got 0.9 s and 1.0 s. That means most of the 1 s is
a clock offset between the camera timestamps and the rest of the system. The images themselves
were only about 0.0–0.1 s old when they arrived. The controller is not affected by the clock
offset, because it never uses the image stamp. Anyone analysing the bags offline needs to
correct for it.

## 9. When it stops and releases

$$
h = z_{tag} - z \le 2\text{ m} \;\Rightarrow\; \text{hold; trigger release once}
$$

When that condition is met, the controller sets `is_holding`, starts `servo_release.py` in a
background thread (exactly once), and from then on publishes only the `OffboardControlMode`
heartbeat, with no new trajectory setpoints. PX4 stays in OFFBOARD and holds the last setpoint.
The heartbeat matters because PX4 leaves OFFBOARD (failsafe) if the heartbeat stops for longer
than `COM_OF_LOSS_T` = 1 s. The release itself is described in
[mission, payload and RTL](mission-payload-rtl.md#payload-release).

## 10. Arming and the OFFBOARD handshake

PX4 refuses to switch to OFFBOARD unless it is already receiving setpoints. So the controller
streams them first:

| Tick (×0.1 s after feedback is valid) | Action |
|---|---|
| 0 | Latch home position, $z_{hold} = z_{home} - 5$ |
| 0 onwards | Publish `OffboardControlMode` + `TrajectorySetpoint` every tick |
| 10 | `VEHICLE_CMD_COMPONENT_ARM_DISARM` (arm) |
| 20 | `VEHICLE_CMD_DO_SET_MODE` with param1 = 1, param2 = 6 (custom mode → OFFBOARD) |

Nothing happens until PX4 reports `xy_valid` and `z_valid` and at least one attitude message has
arrived. The hold altitude is also relative now. In log 53 the take-off code sent an absolute $z = -5$
setpoint, but the EKF origin was 11.3 m above the ground at arming ($z = +11.27$ m), so the
aircraft climbed 16.4 m instead of 5 m (details in
[field tests](field-tests.md#log-53-the-16-m-climb)). `hold_release.py` latches the home
altitude and holds at $z_{home} - 5$ instead.
