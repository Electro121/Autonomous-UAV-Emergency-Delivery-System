#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
)

# ---- tunables ----
STALE_FEEDBACK_ABORT_SEC = 1.0      # abort if no position update for this long
ALTITUDE_ERROR_ABORT_M = 3.0        # abort if |current - target| exceeds this
ARM_AFTER_TICKS = 10                # ticks (at 10Hz) after valid position before arming
OFFBOARD_AFTER_TICKS = 20           # ticks after valid position before requesting OFFBOARD
SAFETY_CHECK_GRACE_TICKS = 50       # don't safety-abort until controller has had time to converge


class TakeoffHold(Node):
    def __init__(self):
        super().__init__('takeoff_hold')

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,          # fix 06 (was TRANSIENT_LOCAL)
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.offboard_control_mode_publisher = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.trajectory_setpoint_publisher = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.vehicle_command_publisher = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile)

        self.vehicle_local_position_subscriber = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',           # fix 05 (was unversioned)
            self.vehicle_local_position_callback,
            qos_profile,
        )

        # -- live feedback state --
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_z = 0.0
        self.position_valid = False           # true once PX4 reports xy_valid AND z_valid
        self.last_position_stamp = None

        # -- home / target, computed once feedback is valid (fix 01) --
        self.home_x = None
        self.home_y = None
        self.home_z = None
        self.target_z = None                  # absolute local z we actually publish

        self.declare_parameter("position", [0.0, 0.0, -5.0])
        param = self.get_parameter("position").value
        self.target_xy_offset = (param[0], param[1])   # reserved for future lateral offset use
        self.target_relative_climb = param[2]           # NED: negative = up, RELATIVE to takeoff pt
        self.add_on_set_parameters_callback(self.parameters_callback)

        # -- sequencing --
        self.ticks_since_valid = 0
        self.armed_sent = False
        self.offboard_sent = False
        self.aborted = False

        self.timer = self.create_timer(0.1, self.timer_callback)  # 10 Hz
        self.get_logger().info(
            'takeoff_hold started — waiting for valid position feedback before doing anything...')

    # ------------------------------------------------------------------ #
    # Parameters
    # ------------------------------------------------------------------ #

    def parameters_callback(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for param in params:
            if param.name == "position" and len(param.value) == 3:
                self.target_xy_offset = (param.value[0], param.value[1])
                self.target_relative_climb = param.value[2]
                if self.home_z is not None:
                    self.target_z = self.home_z + self.target_relative_climb
                self.get_logger().info(
                    f'Target updated: relative_climb={self.target_relative_climb:.2f}m')
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ #
    # Feedback
    # ------------------------------------------------------------------ #

    def vehicle_local_position_callback(self, msg):
        self.current_x = msg.x
        self.current_y = msg.y
        self.current_z = msg.z
        self.last_position_stamp = self.get_clock().now()

        # Fix: don't trust the estimate until PX4 itself says it's valid.
        if msg.xy_valid and msg.z_valid:
            self.position_valid = True

    # ------------------------------------------------------------------ #
    # Main loop
    # ------------------------------------------------------------------ #

    def timer_callback(self):
        if self.aborted:
            return

        if not self.position_valid:
            if self.ticks_since_valid % 20 == 0:
                self.get_logger().warn('Waiting for valid local position (xy_valid & z_valid)...')
            self.ticks_since_valid += 1
            return

        # Latch home position + compute an ABSOLUTE target from a RELATIVE climb (fix 01).
        # This is the fix for the original incident: target is anchored to where we
        # actually measured ourselves to be, not to an assumed z=0.
        if self.home_z is None:
            self.home_x = self.current_x
            self.home_y = self.current_y
            self.home_z = self.current_z
            self.target_z = self.home_z + self.target_relative_climb
            self.get_logger().info(
                f'Home latched: x={self.home_x:.2f} y={self.home_y:.2f} z={self.home_z:.2f}  '
                f'-> target_z={self.target_z:.2f} (relative climb {self.target_relative_climb:.2f}m)'
            )
            if abs(self.home_z) > 2.0:
                self.get_logger().warn(
                    f'Home z is {self.home_z:.2f}m, not near 0 — local origin offset detected. '
                    f'Target has been computed relative to it, but consider this a sign the '
                    f'barometer/EKF origin may need attention before trusting absolute altitude.'
                )

        # Safety abort: stale feedback.
        if self.last_position_stamp is not None:
            stale_sec = (self.get_clock().now() - self.last_position_stamp).nanoseconds / 1e9
            if self.ticks_since_valid > SAFETY_CHECK_GRACE_TICKS and stale_sec > STALE_FEEDBACK_ABORT_SEC:
                self.safety_abort(f'Position feedback stale for {stale_sec:.1f}s')
                return

        # Safety abort: altitude diverging hard from target — this is what should
        # have caught the original incident automatically.
        if self.ticks_since_valid > SAFETY_CHECK_GRACE_TICKS:
            error = abs(self.current_z - self.target_z)
            if error > ALTITUDE_ERROR_ABORT_M:
                self.safety_abort(
                    f'Altitude error {error:.1f}m exceeds {ALTITUDE_ERROR_ABORT_M}m safety margin')
                return

        self.publish_offboard_control_mode()
        self.publish_trajectory_setpoint()

        if self.ticks_since_valid == ARM_AFTER_TICKS and not self.armed_sent:
            self.arm()
            self.armed_sent = True
        if self.ticks_since_valid == OFFBOARD_AFTER_TICKS and not self.offboard_sent:
            self.engage_offboard_mode()
            self.offboard_sent = True

        self.ticks_since_valid += 1

        if self.ticks_since_valid % 10 == 0:
            alt_above_home = -(self.current_z - self.home_z)
            self.get_logger().info(f'Altitude above takeoff point: {alt_above_home:.2f} m')

    # ------------------------------------------------------------------ #
    # Publishing
    # ------------------------------------------------------------------ #

    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_control_mode_publisher.publish(msg)

    def publish_trajectory_setpoint(self):
        x, y, z = self.home_x, self.home_y, self.target_z
        values = (x, y, z)
        if any(v is None or math.isnan(v) for v in values):
            self.safety_abort('Attempted to publish an invalid (NaN) setpoint')
            return

        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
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
        self.get_logger().info('Arming drone...')

    def disarm(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
        self.get_logger().info('Disarming drone...')

    def engage_offboard_mode(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self.get_logger().info('Switching to offboard mode...')

    def land(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.get_logger().info('Commanding land...')

    def safety_abort(self, reason):
        if self.aborted:
            return
        self.aborted = True
        self.get_logger().error(f'SAFETY ABORT: {reason} — commanding land')
        self.land()


def main(args=None):
    rclpy.init(args=args)
    node = TakeoffHold()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
        node.land()
        rclpy.spin_once(node, timeout_sec=1)  # give PX4 time to receive the land command
        # PX4 auto-disarms after landing — no explicit disarm() here on purpose

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()