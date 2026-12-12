#!/usr/bin/env python3

import rclpy
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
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
import time


# ---------------------------------------------------------
# Helper functions
# ---------------------------------------------------------

def quaternion_to_rotation_matrix(q):
    w, x, y, z = q
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
        [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)],
    ])


def clamp(value, limit):
    return max(-limit, min(limit, value))


def get_tag_world(marker_pos, vehicle_pos, vehicle_quat):
    R_optical_to_NED = np.array([
        [0, -1, 0],
        [1,  0, 0],
        [0,  0, 1]
    ])

    camera_offset = np.array([0.0, 0.0, -0.1])
    R_drone = quaternion_to_rotation_matrix(vehicle_quat)

    p_optical = np.array(marker_pos)
    p_body = R_optical_to_NED @ p_optical + camera_offset
    p_world = R_drone @ p_body

    return np.array(vehicle_pos) + p_world


# ---------------------------------------------------------
# Lifecycle Node
# ---------------------------------------------------------

class ArucoLanding(LifecycleNode):

    def __init__(self):
        super().__init__('aruco_landing_controller')

    # -------------------------------------------------
    # CONFIGURE
    # -------------------------------------------------
    def on_configure(self, state: State):
        self.get_logger().info("Configuring...")

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        default_qos = QoSProfile(depth=10)

        # State variables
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

        self.last_known_tag_x = None
        self.last_known_tag_y = None

        self.last_marker_time = 0.0
        self.marker_timeout = 0.5

        self.hold_z = -5.0

        self.kp = 0.7
        self.max_step = 0.8

        self.descent_step = 0.5
        self.center_threshold = 0.15
        self.land_z_threshold = -0.1

        self.is_landed = False

        # Subscribers
        self.create_subscription(VehicleLocalPosition,
            "/fmu/out/vehicle_local_position", self.position_callback, px4_qos)
        self.create_subscription(VehicleStatus,
            "/fmu/out/vehicle_status", self.status_callback, px4_qos)
        self.create_subscription(VehicleAttitude,
            "/fmu/out/vehicle_attitude", self.attitude_callback, px4_qos)
        self.create_subscription(PoseStamped,
            "/aruco/pose", self.marker_callback, default_qos)

        # Publishers
        self.offboard_control_mode_publisher = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", px4_qos)
        self.trajectory_setpoint_publisher = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", px4_qos)
        self.vehicle_command_publisher = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", px4_qos)

        # IMPORTANT: heartbeat always running
        self.offboard_timer = self.create_timer(
            0.1, self.publish_offboard_control_mode
        )

        # Control loop (only active state)
        self.control_timer = None

        return TransitionCallbackReturn.SUCCESS

    # -------------------------------------------------
    # ACTIVATE
    # -------------------------------------------------
    def on_activate(self, state: State):
        self.get_logger().info("Activated")

        self.control_timer = self.create_timer(0.1, self.timer_callback)

        return TransitionCallbackReturn.SUCCESS

    # -------------------------------------------------
    # DEACTIVATE
    # -------------------------------------------------
    def on_deactivate(self, state: State):
        self.get_logger().info("Deactivated")

        if self.control_timer:
            self.control_timer.cancel()
            self.control_timer = None

        return TransitionCallbackReturn.SUCCESS

    # -------------------------------------------------
    # CLEANUP
    # -------------------------------------------------
    def on_cleanup(self, state: State):
        self.get_logger().info("Cleaning up")

        if self.control_timer:
            self.control_timer.cancel()

        if self.offboard_timer:
            self.offboard_timer.cancel()

        return TransitionCallbackReturn.SUCCESS

    # -------------------------------------------------
    # Callbacks
    # -------------------------------------------------

    def position_callback(self, msg):
        self.current_x = msg.x
        self.current_y = msg.y
        self.current_z = msg.z

    def status_callback(self, msg):
        self.is_armed = (msg.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        self.nav_state = msg.nav_state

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
    # PX4 helpers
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
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def engage_offboard_mode(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
    def set_mode(self, mode):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            1.0,
            float(mode)
        )

    # -------------------------------------------------
    # Control loop
    # -------------------------------------------------

    def timer_callback(self):

        if not self.home_set:
            self.home_x = self.current_x
            self.home_y = self.current_y
            self.home_set = True

        current_time = self.get_clock().now().nanoseconds / 1e9

        if self.offboard_setpoint_counter == 10:
            self.arm()
        if self.offboard_setpoint_counter == 20:
            self.engage_offboard_mode()

        if self.is_landed:
            return

        # Marker timeout
        if self.marker_visible:
            if (current_time - self.last_marker_time) > self.marker_timeout:
                self.marker_visible = False

        # Control logic (UNCHANGED)
        if self.marker_visible:
            self.marker_world = get_tag_world(
                self.marker_pos,
                [self.current_x, self.current_y, self.current_z],
                self.vehicle_quat
            )

            self.last_known_tag_x = self.marker_world[0]
            self.last_known_tag_y = self.marker_world[1]

            error_x = self.marker_world[0] - self.current_x
            error_y = self.marker_world[1] - self.current_y
            dist = math.sqrt(error_x**2 + error_y**2)

            step_x = clamp(self.kp * error_x, self.max_step)
            step_y = clamp(self.kp * error_y, self.max_step)

            target_x = self.current_x + step_x
            target_y = self.current_y + step_y

            target_z = self.current_z + self.descent_step if dist < self.center_threshold else self.hold_z

        elif self.last_known_tag_x is not None:
            target_x = self.last_known_tag_x
            target_y = self.last_known_tag_y
            target_z = self.current_z + self.descent_step if self.current_z > -1.0 else self.hold_z
        else:
            target_x = self.home_x
            target_y = self.home_y
            target_z = self.hold_z

        if self.current_z > self.land_z_threshold:
            self.is_landed = True
            self.get_logger().info("Landing Successful!!!")
            self.get_logger().info("Releasing Payload...")

            # Stop control loop immediately
            if self.control_timer:
                self.control_timer.cancel()
                self.control_timer = None

            self.rtl_timer = self.create_timer(5.0, self.return_home)
            return

        self.publish_trajectory_setpoint(target_x, target_y, target_z)
        self.offboard_setpoint_counter += 1
    
    def return_home(self):
        self.rtl_timer.cancel()
        self.rtl_timer = None

        # Stop offboard heartbeat FIRST so PX4 exits offboard mode cleanly
        if self.offboard_timer:
            self.offboard_timer.cancel()
            self.offboard_timer = None

        self.get_logger().info("Switching to RTL. Returning home.")
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH
        )


# ---------------------------------------------------------
# Main
# ---------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = ArucoLanding()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()