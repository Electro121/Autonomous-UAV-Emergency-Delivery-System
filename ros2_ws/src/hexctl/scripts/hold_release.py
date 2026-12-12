#!/usr/bin/env python3

import math
import subprocess
import threading
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
    VehicleAttitude,
)

# ---------------------------------------------------------
# Tunables
# ---------------------------------------------------------
MARKER_TIMEOUT_SEC = 0.5
LAST_KNOWN_TIMEOUT_SEC = 2.0
ARM_AFTER_TICKS = 10
OFFBOARD_AFTER_TICKS = 20
HOLD_RELATIVE_ALTITUDE = -5.0

SERVO_RELEASE_SCRIPT = "/home/axion/servo_release.py"
SERVO_RELEASE_TIMEOUT_SEC = 20  # servo_release.py itself waits up to 12s for "OK RETURNED"


# ---------------------------------------------------------
# Helper functions
# ---------------------------------------------------------

def quaternion_to_rotation_matrix(q):
    w, x, y, z = q
    R = np.array([
        [1 - 2*(y*y + z*z),     2*(x*y - w*z),     2*(x*z + w*y)],
        [    2*(x*y + w*z), 1 - 2*(x*x + z*z),     2*(y*z - w*x)],
        [    2*(x*z - w*y),     2*(y*z + w*x), 1 - 2*(x*x + y*y)],
    ])
    return R


def clamp(value, limit):
    return max(-limit, min(limit, value))


def is_finite_vec(vec):
    return all(math.isfinite(v) for v in vec)


def get_tag_world(marker_pos, vehicle_pos, vehicle_quat):
    R_optical_to_NED = np.array([
        [0, -1, 0],
        [1,  0, 0],
        [0,  0, 1]
    ], dtype=float)

    camera_offset = np.array([0.0, 0.0, -0.1])
    R_drone = quaternion_to_rotation_matrix(vehicle_quat)
    p_optical = np.array(marker_pos)
    p_body = R_optical_to_NED @ p_optical
    p_body += camera_offset
    p_world = R_drone @ p_body
    tag_world = np.array(vehicle_pos) + p_world
    return tag_world


# ---------------------------------------------------------
# Main Node
# ---------------------------------------------------------

class ArucoLanding(Node):

    def __init__(self):
        super().__init__('aruco_landing_controller')
        self.get_logger().info("Aruco Landing Controller Started")

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,          # fix 01 (was TRANSIENT_LOCAL)
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        # NOTE: verify this actually matches your ArUco node's publisher QoS —
        # don't assume compatibility just because it hasn't broken yet.
        default_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        # -------------------------------------------------
        # State variables
        # -------------------------------------------------
        self.offboard_setpoint_counter = 0
        self.is_armed = False
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_z = 0.0
        self.position_valid = False        # fix 05: PX4-confirmed xy_valid & z_valid

        self.vehicle_quat = [1.0, 0.0, 0.0, 0.0]
        self.attitude_valid = False         # fix 05: at least one real attitude msg received

        self.home_x = 0.0
        self.home_y = 0.0
        self.home_z = 0.0
        self.hold_z = None                  # fix 03: computed once home_z is known
        self.home_set = False

        self.marker_visible = False
        self.marker_pos = [0.0, 0.0, 0.0]
        self.marker_world = None

        # Last KNOWN good world position of the tag, with a timestamp so we
        # can tell how stale it is (fix 06).
        self.last_known_tag_x = None
        self.last_known_tag_y = None
        self.last_known_tag_z = None
        self.last_known_tag_time = None

        self.last_marker_time = 0.0

        # Controller parameters
        self.kp = 0.7
        self.max_step = 0.8

        # Descent parameters
        self.descent_step = 0.5      # metres to descend per tick (NED: positive = down)
        self.center_threshold = 0.15 # metres — must be within this to descend

        # Height (metres) above the marker at which we stop descending and hold.
        self.hold_height_above_marker = 2.0
        self.is_holding = False
        self.release_triggered = False   # edge-guard: fire servo release exactly once

        # -------------------------------------------------
        # Subscribers
        # -------------------------------------------------
        self.create_subscription(VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1", self.position_callback, px4_qos)   # fix 02
        self.create_subscription(VehicleStatus,
            "/fmu/out/vehicle_status_v1", self.status_callback, px4_qos)             # fix 02
        self.create_subscription(VehicleAttitude,
            "/fmu/out/vehicle_attitude", self.attitude_callback, px4_qos)
        self.create_subscription(PoseStamped,
            "/aruco/pose", self.marker_callback, default_qos)

        # -------------------------------------------------
        # Publishers
        # -------------------------------------------------
        self.offboard_control_mode_publisher = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", px4_qos)
        self.trajectory_setpoint_publisher = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", px4_qos)
        self.vehicle_command_publisher = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", px4_qos)

        self.timer = self.create_timer(0.1, self.timer_callback)

    # -------------------------------------------------
    # Callbacks
    # -------------------------------------------------

    def position_callback(self, msg):
        self.current_x = msg.x
        self.current_y = msg.y
        self.current_z = msg.z
        if msg.xy_valid and msg.z_valid:
            self.position_valid = True

    def status_callback(self, msg):
        was_armed = self.is_armed
        self.is_armed = (msg.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        self.nav_state = msg.nav_state
        if not was_armed and self.is_armed:
            self.get_logger().info("Vehicle ARMED")
        if was_armed and not self.is_armed:
            self.get_logger().info("Vehicle DISARMED")

    def attitude_callback(self, msg):
        self.vehicle_quat = [msg.q[0], msg.q[1], msg.q[2], msg.q[3]]
        self.attitude_valid = True

    def marker_callback(self, msg):
        pos = [
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
        ]
        if not is_finite_vec(pos):
            self.get_logger().warn("Discarded non-finite marker detection")
            return
        self.marker_visible = True
        self.last_marker_time = self.get_clock().now().nanoseconds / 1e9
        self.marker_pos = pos

    # -------------------------------------------------
    # PX4 command helpers
    # -------------------------------------------------

    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_control_mode_publisher.publish(msg)

    def publish_trajectory_setpoint(self, x, y, z):
        values = (x, y, z)
        if any(v is None or not math.isfinite(v) for v in values):   # fix 04
            self.get_logger().error(
                f"Blocked non-finite setpoint ({x}, {y}, {z}) — holding current position instead")
            x, y, z = self.current_x, self.current_y, self.current_z
            if not is_finite_vec((x, y, z)):
                self.get_logger().error("current position also invalid — not publishing a setpoint")
                return

        msg = TrajectorySetpoint()
        msg.position = [float(x), float(y), float(z)]
        msg.yaw = float('nan')
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_publisher.publish(msg)

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_command_publisher.publish(msg)

    def arm(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def engage_offboard_mode(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)

    # -------------------------------------------------
    # Servo release
    # -------------------------------------------------

    def trigger_servo_release(self):
        """
        Runs servo_release.py in a background thread so its blocking
        serial wait (~12s for "OK RETURNED") never stalls timer_callback,
        offboard setpoint publishing, or any other subscription callback.
        """
        def _run():
            self.get_logger().info(f"Triggering servo release via {SERVO_RELEASE_SCRIPT} ...")
            try:
                result = subprocess.run(
                    ["python3", SERVO_RELEASE_SCRIPT],
                    capture_output=True,
                    text=True,
                    timeout=SERVO_RELEASE_TIMEOUT_SEC,
                )
                if result.stdout:
                    self.get_logger().info(f"servo_release.py stdout:\n{result.stdout.strip()}")
                if result.returncode != 0:
                    self.get_logger().error(
                        f"servo_release.py exited with code {result.returncode}: "
                        f"{result.stderr.strip()}")
                else:
                    self.get_logger().info("servo_release.py completed successfully")
            except subprocess.TimeoutExpired:
                self.get_logger().error(
                    f"servo_release.py did not finish within {SERVO_RELEASE_TIMEOUT_SEC}s")
            except FileNotFoundError:
                self.get_logger().error(
                    f"servo_release.py not found at {SERVO_RELEASE_SCRIPT} — check the path")
            except Exception as e:
                self.get_logger().error(f"Failed to run servo_release.py: {e}")

        threading.Thread(target=_run, daemon=True).start()

    # -------------------------------------------------
    # Main control loop
    # -------------------------------------------------

    def timer_callback(self):

        # fix 05: don't latch home, don't arm, don't do anything until feedback is real.
        if not (self.position_valid and self.attitude_valid):
            if self.offboard_setpoint_counter % 20 == 0:
                self.get_logger().warn(
                    f"Waiting for valid feedback "
                    f"(position_valid={self.position_valid}, attitude_valid={self.attitude_valid})...")
            return

        if not self.home_set:
            self.home_x = self.current_x
            self.home_y = self.current_y
            self.home_z = self.current_z
            self.hold_z = self.home_z + HOLD_RELATIVE_ALTITUDE   # fix 03
            self.home_set = True
            self.get_logger().info(
                f"Home latched: x={self.home_x:.2f} y={self.home_y:.2f} z={self.home_z:.2f} "
                f"-> hold_z={self.hold_z:.2f}")

        self.publish_offboard_control_mode()

        current_time = self.get_clock().now().nanoseconds / 1e9

        if self.offboard_setpoint_counter == ARM_AFTER_TICKS:
            self.arm()
        if self.offboard_setpoint_counter == OFFBOARD_AFTER_TICKS:
            self.engage_offboard_mode()

        # fix 07: warn (don't silently continue) if we think we're commanding
        # offboard setpoints but the vehicle has actually left OFFBOARD.
        if (self.offboard_setpoint_counter > OFFBOARD_AFTER_TICKS
                and self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD
                and self.offboard_setpoint_counter % 20 == 0):
            self.get_logger().warn(
                f"Publishing setpoints but nav_state={self.nav_state} is not OFFBOARD — "
                f"vehicle is not following these commands")

        # Already holding at target height — do nothing further
        if self.is_holding:
            return

        # -------------------------------------------------
        # Marker timeout
        # -------------------------------------------------
        if self.marker_visible:
            if (current_time - self.last_marker_time) > MARKER_TIMEOUT_SEC:
                self.marker_visible = False
                self.get_logger().warn("Marker lost (timeout)")

        # -------------------------------------------------
        # Control logic
        # -------------------------------------------------

        if self.marker_visible:

            marker_world = get_tag_world(
                self.marker_pos,
                [self.current_x, self.current_y, self.current_z],
                self.vehicle_quat
            )
            if not is_finite_vec(marker_world):
                self.get_logger().warn("Computed tag world position is non-finite — ignoring this tick")
                target_x, target_y, target_z = self.current_x, self.current_y, self.current_z
            else:
                self.marker_world = marker_world
                self.last_known_tag_x, self.last_known_tag_y, self.last_known_tag_z = marker_world
                self.last_known_tag_time = current_time

                error_x = marker_world[0] - self.current_x
                error_y = marker_world[1] - self.current_y
                dist = math.sqrt(error_x**2 + error_y**2)

                step_x = clamp(self.kp * error_x, self.max_step)
                step_y = clamp(self.kp * error_y, self.max_step)

                target_x = self.current_x + step_x
                target_y = self.current_y + step_y

                hold_z_boundary = marker_world[2] - self.hold_height_above_marker
                if dist < self.center_threshold:
                    target_z = min(self.current_z + self.descent_step, hold_z_boundary)
                else:
                    target_z = self.hold_z  # center first

                self.get_logger().info(
                    f"TRACKING | Drone ({self.current_x:.2f},{self.current_y:.2f},{self.current_z:.2f}) "
                    f"Tag ({marker_world[0]:.2f},{marker_world[1]:.2f}) "
                    f"dist={dist:.2f}m Step ({step_x:.2f},{step_y:.2f}) "
                    f"target_z={target_z:.2f}"
                )

        elif (self.last_known_tag_x is not None
              and self.last_known_tag_time is not None
              and (current_time - self.last_known_tag_time) < LAST_KNOWN_TIMEOUT_SEC):
            # Marker not visible but we recently knew where it was (fix 06: time-boxed).

            error_x = self.last_known_tag_x - self.current_x
            error_y = self.last_known_tag_y - self.current_y
            dist = math.sqrt(error_x**2 + error_y**2)

            step_x = clamp(self.kp * error_x, self.max_step)
            step_y = clamp(self.kp * error_y, self.max_step)

            target_x = self.current_x + step_x
            target_y = self.current_y + step_y

            height_above_marker = self.last_known_tag_z - self.current_z
            hold_z_boundary = self.last_known_tag_z - self.hold_height_above_marker
            age = current_time - self.last_known_tag_time
            if height_above_marker > self.hold_height_above_marker:
                target_z = min(self.current_z + self.descent_step, hold_z_boundary)
                self.get_logger().info(
                    f"LAST KNOWN ({age:.1f}s old) | Descending blind to "
                    f"({self.last_known_tag_x:.2f},{self.last_known_tag_y:.2f}) "
                    f"z={self.current_z:.2f}"
                )
            else:
                target_z = self.hold_z
                self.get_logger().info(f"LAST KNOWN ({age:.1f}s old) | Holding")

        elif self.last_known_tag_x is not None:
            # fix 06: last-known data is too stale to trust — stop, don't dive
            # blind and don't lurch back to home either. Hold exactly where we are.
            target_x, target_y, target_z = self.current_x, self.current_y, self.current_z
            self.get_logger().warn(
                f"Last known marker position is stale "
                f"(>{LAST_KNOWN_TIMEOUT_SEC:.1f}s old) — holding current position, "
                f"not descending blind")

        else:
            # Never seen marker — hold home
            target_x = self.home_x
            target_y = self.home_y
            target_z = self.hold_z
            self.get_logger().info("NO MARKER | Holding home")

        # -------------------------------------------------
        # Hold-height detection
        # -------------------------------------------------
        if self.last_known_tag_z is not None:
            height_above_marker = self.last_known_tag_z - self.current_z
            if height_above_marker <= self.hold_height_above_marker:
                self.is_holding = True
                self.get_logger().info(
                    f"HOLD | Reached {self.hold_height_above_marker:.1f}m above marker "
                    f"(height={height_above_marker:.2f}) — holding position"
                )
                if not self.release_triggered:
                    self.release_triggered = True
                    self.trigger_servo_release()
                return

        self.publish_trajectory_setpoint(target_x, target_y, target_z)
        self.offboard_setpoint_counter += 1


# ---------------------------------------------------------
# Main
# ---------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = ArucoLanding()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()