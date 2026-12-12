#!/usr/bin/env python3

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
import math
import numpy as np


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
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        default_qos = QoSProfile(depth=10)

        # -------------------------------------------------
        # State variables
        # -------------------------------------------------
        self.offboard_setpoint_counter = 0
        self.is_armed = False
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_z = 0.0

        self.vehicle_quat = [1.0, 0.0, 0.0, 0.0]

        self.home_x = 0.0
        self.home_y = 0.0
        self.home_set = False

        self.marker_visible = False
        self.marker_pos = [0.0, 0.0, 0.0]
        self.marker_world = None

        # Last KNOWN good world position of the tag.
        # This is the key fix: when the marker disappears near the ground,
        # we keep flying to the last known position instead of returning home.
        self.last_known_tag_x = None
        self.last_known_tag_y = None

        self.last_marker_time = 0.0
        self.marker_timeout = 0.5

        self.hold_z = -5.0

        # Controller parameters
        self.kp = 0.7
        self.max_step = 0.8

        # Descent parameters
        self.descent_step = 0.5      # metres to descend per tick (NED: positive = down)
        self.center_threshold = 0.15 # metres — must be within this to descend
        self.land_z_threshold = 0.1 # NED altitude — below this we consider landed
                                     # (NED negative = up, so -0.3 means 30cm above ground)

        # FIX: is_landed is an instance variable, NOT a global
        self.is_landed = False

        # -------------------------------------------------
        # Subscribers
        # -------------------------------------------------
        self.create_subscription(VehicleLocalPosition,
            "/fmu/out/vehicle_local_position", self.position_callback, px4_qos)
        self.create_subscription(VehicleStatus,
            "/fmu/out/vehicle_status", self.status_callback, px4_qos)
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

    def marker_callback(self, msg):
        self.marker_visible = True
        self.last_marker_time = self.get_clock().now().nanoseconds / 1e9
        self.marker_pos = [
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
        ]

    # -------------------------------------------------
    # PX4 command helpers
    # -------------------------------------------------

    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_control_mode_publisher.publish(msg)

    def publish_trajectory_setpoint(self, x, y, z):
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
    # Main control loop
    # -------------------------------------------------

    def timer_callback(self):

        if not self.home_set:
            self.home_x = self.current_x
            self.home_y = self.current_y
            self.home_set = True

        self.publish_offboard_control_mode()

        current_time = self.get_clock().now().nanoseconds / 1e9

        if self.offboard_setpoint_counter == 10:
            self.arm()
        if self.offboard_setpoint_counter == 20:
            self.engage_offboard_mode()

        # Already landed — do nothing
        if self.is_landed:
            return

        # -------------------------------------------------
        # Marker timeout
        # -------------------------------------------------
        if self.marker_visible:
            if (current_time - self.last_marker_time) > self.marker_timeout:
                self.marker_visible = False
                self.get_logger().warn("Marker lost (timeout)")

        # -------------------------------------------------
        # Control logic
        # -------------------------------------------------

        if self.marker_visible:

            # Compute world position of tag
            self.marker_world = get_tag_world(
                self.marker_pos,
                [self.current_x, self.current_y, self.current_z],
                self.vehicle_quat
            )

            # Save last known tag position — used when marker disappears near ground
            self.last_known_tag_x = self.marker_world[0]
            self.last_known_tag_y = self.marker_world[1]

            error_x = self.marker_world[0] - self.current_x
            error_y = self.marker_world[1] - self.current_y
            dist = math.sqrt(error_x**2 + error_y**2)

            step_x = clamp(self.kp * error_x, self.max_step)
            step_y = clamp(self.kp * error_y, self.max_step)

            target_x = self.current_x + step_x
            target_y = self.current_y + step_y

            # Descend only when centered, otherwise hold altitude
            if dist < self.center_threshold:
                target_z = self.current_z + self.descent_step  # descend
            else:
                target_z = self.hold_z  # center first

            self.get_logger().info(
                f"TRACKING | Drone ({self.current_x:.2f},{self.current_y:.2f},{self.current_z:.2f}) "
                f"Tag ({self.marker_world[0]:.2f},{self.marker_world[1]:.2f}) "
                f"dist={dist:.2f}m Step ({step_x:.2f},{step_y:.2f}) "
                f"target_z={target_z:.2f}"
            )

        elif self.last_known_tag_x is not None:
            # Marker not visible but we know where it was.
            # If we are close to the ground, keep descending to that XY position.
            # This handles the case where the marker leaves the camera FOV at low altitude.

            error_x = self.last_known_tag_x - self.current_x
            error_y = self.last_known_tag_y - self.current_y
            dist = math.sqrt(error_x**2 + error_y**2)

            step_x = clamp(self.kp * error_x, self.max_step)
            step_y = clamp(self.kp * error_y, self.max_step)

            target_x = self.current_x + step_x
            target_y = self.current_y + step_y

            # Only keep descending if we were already low — otherwise return to hold_z
            if self.current_z > -1.0:  # NED: -1.0 means 1 metre above ground
                target_z = self.current_z + self.descent_step
                self.get_logger().info(
                    f"LAST KNOWN | Descending blind to "
                    f"({self.last_known_tag_x:.2f},{self.last_known_tag_y:.2f}) "
                    f"z={self.current_z:.2f}"
                )
            else:
                target_z = self.hold_z
                self.get_logger().info(
                    f"NO MARKER | Holding home"
                )

        else:
            # Never seen marker — hold home
            target_x = self.home_x
            target_y = self.home_y
            target_z = self.hold_z
            self.get_logger().info("NO MARKER | Holding home")

        # -------------------------------------------------
        # Landing detection
        # FIX: check self.current_z (actual altitude), not self.hold_z (a constant)
        # In NED: ground = 0, so current_z close to 0 means landed
        # -------------------------------------------------
        if self.current_z > self.land_z_threshold:  # e.g. current_z > -0.3
            self.is_landed = True
            self.get_logger().info(
                f"LANDED at z={self.current_z:.2f} — stopping controller"
            )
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