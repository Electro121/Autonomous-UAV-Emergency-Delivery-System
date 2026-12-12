#!/usr/bin/env python3

import rclpy
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition

class TakeoffHold(LifecycleNode):
    def __init__(self):
        super().__init__('takeoff_hold')

    #---------------------------------------------
    # CONFIGURE
    #---------------------------------------------
    def on_configure(self, state: State):
        self.get_logger().info('Configuring...')
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        self.offboard_control_mode_publisher = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        
        self.trajectory_setpoint_publisher = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        
        self.vehicle_command_publisher = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos_profile)
        
        self.vehicle_local_position_subscriber = self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position', 
            self.vehicle_local_position_callback, qos_profile)
        
        self.offboard_setpoint_counter = 0
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_altitude = 0.0
        self.home_x = 0.0
        self.home_y = 0.0
        self.target_altitude = -5.0  # NED frame: negative is up. It is also default takeoff parameter.

        self.declare_parameter("position", [self.home_x, self.home_y, self.target_altitude])
        param = self.get_parameter("position").value
        self.home_x = param[0]
        self.home_y = param[1]
        self.target_altitude = param[2]

        self.add_on_set_parameters_callback(self.parameters_callback)

        #self.timer = self.create_timer(0.1, self.timer_callback)
        
        #self.get_logger().info('Takeoff and Hold Node Started!')

        return TransitionCallbackReturn.SUCCESS
    
    # ---------------------------------------------------------
    # ACTIVATE
    # ---------------------------------------------------------
    def on_activate(self, state: State):
        self.get_logger().info("Activated")
        
        self.timer = self.create_timer(0.1, self.timer_callback)

        return TransitionCallbackReturn.SUCCESS
    
    # ---------------------------------------------------------
    # DEACTIVATE
    # ---------------------------------------------------------
    def on_deactivate(self, state: State):
        self.get_logger().info("Deactivated")

        if self.timer:
            self.timer.cancel()
            self.timer = None

        return TransitionCallbackReturn.SUCCESS
    
    # ---------------------------------------------------------
    # CLEANUP
    # ---------------------------------------------------------
    def on_cleanup(self, state: State):
        self.get_logger().info("Cleaninf up")

        if self.timer:
            self.timer.cancel
        return TransitionCallbackReturn.SUCCESS
    
    def parameters_callback(self, params):
        """React to runtime parameter changes"""
        from rcl_interfaces.msg import SetParametersResult
        for param in params:
            if param.name == "position" and len(param.value) == 3:
                self.home_x = param.value[0]
                self.home_y = param.value[1]
                self.target_altitude = param.value[2]
                self.get_logger().info(f'Position updated: x={self.home_x:.2f}, y={self.home_y:.2f}, z={self.target_altitude:.2f}')
        return SetParametersResult(successful=True)

    def vehicle_local_position_callback(self, msg):
        """Get current position"""
        self.current_x = msg.x
        self.current_y = msg.y
        self.current_altitude = msg.z  # NED: negative is up

        X = self.current_x
        Y = self.current_y
        Z = self.current_altitude

        #self.get_logger().info(f'Current Position,  X: {X:.2f}   Y: {Y:.2f}   Z: {Z:.2f}')
    
    def timer_callback(self):
        """Main control loop - runs at 10Hz"""

        if self.offboard_setpoint_counter == 0:
            self.home_x = self.current_x
            self.home_y = self.current_y
        
        self.publish_offboard_control_mode()
        
        self.publish_trajectory_setpoint()
        
        if self.offboard_setpoint_counter == 10:
            self.arm()
        if self.offboard_setpoint_counter == 20:
            self.engage_offboard_mode()
        
        self.offboard_setpoint_counter += 1
        
        # Log current altitude every 1 second (every 10th callback)
        if self.offboard_setpoint_counter % 10 == 0:
            
            altitude_meters = -self.current_altitude  # Convert NED to normal
            
            self.get_logger().info(f'Current altitude: {altitude_meters:.2f} m')
    
    def publish_offboard_control_mode(self):
        """Tell PX4 we want to control position"""
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_control_mode_publisher.publish(msg)
    
    def publish_trajectory_setpoint(self):
        """Send position command: go to 5m altitude, hold XY position"""
        msg = TrajectorySetpoint()
        
        msg.position = [self.home_x, self.home_y, self.target_altitude]  # X, Y, Z (NED)

        #msg.velocity = [float('nan'), float('nan'), float('nan')]
        
        msg.yaw = float('nan')  # if 0.0 face north 
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_publisher.publish(msg)
    
    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        """Send a command to the vehicle"""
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
        """Arm the vehicle"""
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        self.get_logger().info('Arming drone...')
    
    def disarm(self):
        """Disarm the vehicle"""
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
        self.get_logger().info('Disarming drone...')
    
    def engage_offboard_mode(self):
        """Switch to offboard mode"""
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self.get_logger().info('Switching to offboard mode...')



# -----------------------------------------------------------------------
# MAIN
# -----------------------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = TakeoffHold()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()