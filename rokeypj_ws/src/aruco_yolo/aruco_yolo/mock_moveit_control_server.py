#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from turtlebot_cosmo_interface.srv import MoveitControl

class MockMoveitControlServer(Node):
    def __init__(self):
        super().__init__('mock_moveit_control_server')

        # 서비스 생성
        self.srv = self.create_service(
            MoveitControl,
            'moveit_control',
            self.handle_request
        )

        self.get_logger().info("✅ Mock MoveitControl Service Server is ready.")

    def handle_request(self, request, response):
        # 요청 로그 출력
        self.get_logger().info(f"Received request: cmd={request.cmd}, posename='{request.posename}'")
        self.get_logger().info(f"Waypoints received: {len(request.waypoints.poses)} poses")

        # 응답 설정
        response.response = f"✅ Mock response for cmd={request.cmd}, posename='{request.posename}'"
        return response

def main(args=None):
    rclpy.init(args=args)
    node = MockMoveitControlServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
