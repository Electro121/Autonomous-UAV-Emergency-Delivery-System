#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
import time


class MissionController(Node):

    def __init__(self):
        super().__init__('mission_controller')

        self.get_logger().info("Mission Controller Started")

        # Lifecycle service client
        self.cli = self.create_client(
            ChangeState,
            '/aruco_landing_controller/change_state'
        )

        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for lifecycle service...')

        # Start mission
        self.run_mission()

    def change_state(self, transition_id):
        req = ChangeState.Request()
        req.transition.id = transition_id

        future = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is not None:
            success = future.result().success
            self.get_logger().info(f"Transition {transition_id} success: {success}")
            return success
        else:
            self.get_logger().error("Service call failed")
            return False

    def run_mission(self):

        # CONFIGURE
        self.get_logger().info("Configuring Aruco Landing Node...")
        if not self.change_state(Transition.TRANSITION_CONFIGURE):
            return

        time.sleep(1)

        # ACTIVATE
        self.get_logger().info("Activating Aruco Landing Node...")
        if not self.change_state(Transition.TRANSITION_ACTIVATE):
            return

        self.get_logger().info("Mission started successfully!")


def main(args=None):
    rclpy.init(args=args)
    node = MissionController()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()