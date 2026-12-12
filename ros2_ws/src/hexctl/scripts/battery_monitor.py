#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import BatteryStatus

class BatteryMonitor(Node):
    def __init__(self):
        super().__init__('battery_monitor')
        
        # QoS profile to match PX4
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        self.sub = self.create_subscription(BatteryStatus, '/fmu/out/battery_status', self.battery_callback, qos_profile)
        
        self.get_logger().info('Battery Monitor Started!')

    def battery_callback(self, msg):
        voltage = msg.voltage_v
        current = msg.current_a
        remaining = msg.remaining * 100.0

        self.get_logger().info(f'Battery Voltage: {voltage:.2f} V')
        self.get_logger().info(f'Battery Current: {current:.2f} A')
        self.get_logger().info(f'Battery Remaining: {remaining:.1f} %')

        if remaining < 20.0:
            self.get_logger().warn('Battery low! Please land the drone soon.')


def main(args=None):
    rclpy.init(args=args)
    node = BatteryMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()