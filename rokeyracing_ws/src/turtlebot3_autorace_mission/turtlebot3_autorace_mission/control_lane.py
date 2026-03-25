#!/usr/bin/env python3
#
# Copyright 2018 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Author: Leon Jung, Gilbert, Ashe Kim, Hyungyu Kim, ChanHyeong Lee

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from std_msgs.msg import Float64
from std_msgs.msg import UInt8

class ControlLane(Node):

    def __init__(self):
        super().__init__('control_lane')

        # self.image_width = self.declare_parameter('image_width', 320).get_parameter_value().integer_value
        # self.image_height = self.declare_parameter('image_height', 240).get_parameter_value().integer_value
        self.image_width =320
        self.image_height=240

        self.sub_lane = self.create_subscription(
            Float64,
            '/control/lane',
            self.callback_follow_lane,
            1
        )
        self.sub_max_vel = self.create_subscription(
            Float64,
            '/control/max_vel',
            self.callback_get_max_vel,
            1
        )
        self.sub_avoid_cmd = self.create_subscription(
            Twist,
            '/avoid_control',
            self.callback_avoid_cmd,
            1
        )
        self.sub_avoid_active = self.create_subscription(
            Bool,
            '/avoid_active',
            self.callback_avoid_active,
            1
        )

        self.pub_cmd_vel = self.create_publisher(
            Twist,
            '/control/cmd_vel',
            1
        )

        ### added
        self.sub_traffic_light_active = self.create_subscription(
            UInt8,
            '/traffic_status',
            self.callback_traffic_light_active,
            1
        )
        self.traffic_status = 2 # 0:init 1:red 2:yellow 3:green

        ### pick and place
        self.sub_pnp_active = self.create_subscription(
            Bool,
            '/pnp/status',
            self.callback_pnp_active,
            1
        )
        self.sub_pnp_cmd_vel = self.create_subscription(
            Twist,
            '/pnp/cmd_vel',
            self.callback_pnp_cmd_vel,
            1
        )
        self.pnp_status = False
        self.pnp_cmd_vel = Twist()

        ### for speed up by reliability
        self.sub_reliability_WL = self.create_subscription(
            UInt8,
            '/detect/white_line_reliability',
            self.callback_reliability_WL,
            1
        )
        self.sub_reliability_YL = self.create_subscription(
            UInt8,
            '/detect/yellow_line_reliability',
            self.callback_reliability_YL,
            1
        )
        self.reliability_WL = 50
        self.sub_reliability_YL = 50

        # PD control related variables
        self.last_error = 0
        self.MAX_VEL = 0.1

        # Avoidance mode related variables
        self.avoid_active = False
        self.avoid_twist = Twist()


    # added
    def callback_traffic_light_active(self, Uint8_status_msg):
        self.traffic_status = Uint8_status_msg.data

    # pick and place
    def callback_pnp_active(self, bool_msg):
        self.pnp_status = bool_msg.data
    def callback_pnp_cmd_vel(self, twist_msg):
        self.pnp_cmd_vel.linear.x = twist_msg.linear.x
        self.pnp_cmd_vel.angular.z = twist_msg.angular.z

    # spped up!
    def callback_reliability_WL(self, uint8_msg):
        self.reliability_WL = uint8_msg.data
    def callback_reliability_YL(self, uint8_msg):
        self.reliability_YL = uint8_msg.data


    def callback_get_max_vel(self, max_vel_msg):
        self.MAX_VEL = max_vel_msg.data

    def callback_follow_lane(self, desired_center):
        """
        Receive lane center data to generate lane following control commands.

        If avoidance mode is enabled, lane following control is ignored.
        """
        if self.avoid_active:
            return

        center = desired_center.data
        error = center - 500

        Kp = 0.0025
        Kd = 0.007

        angular_z = Kp * error + Kd * (error - self.last_error)
        self.last_error = error

        twist = Twist()
        # Linear velocity: adjust speed based on error (maximum 0.05 limit) -> 1.5!!!!
        if self.reliability_WL > 90 and self.reliability_YL > 90:
            self.MAX_VEL = 0.05 * (1 + ((self.reliability_WL+self.reliability_YL)-180)/10)
        else:
            self.MAX_VEL = 0.05


        if self.pnp_status:
            twist.linear.x = self.pnp_cmd_vel.linear.x
            twist.angular.z = self.pnp_cmd_vel.angular.z
        # replaced # changhyeon 7.18 17:41
        elif self.traffic_status in [0,2,3]:
            twist.linear.x = min(self.MAX_VEL * (max(1 - abs(error) / 500, 0) ** 2.2), 0.1) # 0.05
            twist.angular.z = -max(angular_z, -2.0) if angular_z < 0 else -min(angular_z, 2.0)
        else:
            self.get_logger().info('Red Light Detected')
            twist.linear.x = 0.0
            twist.angular.z = 0.0

        self.pub_cmd_vel.publish(twist)


    def callback_avoid_cmd(self, twist_msg):
        self.avoid_twist = twist_msg

        if self.avoid_active:
            self.pub_cmd_vel.publish(self.avoid_twist)

    def callback_avoid_active(self, bool_msg):
        self.avoid_active = bool_msg.data
        if self.avoid_active:
            self.get_logger().info('Avoidance mode activated.')
        else:
            self.get_logger().info('Avoidance mode deactivated. Returning to lane following.')

    def shut_down(self):
        self.get_logger().info('Shutting down. cmd_vel will be 0')
        twist = Twist()
        self.pub_cmd_vel.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = ControlLane()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shut_down()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()