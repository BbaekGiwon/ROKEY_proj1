#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Camera Frame Capture and JPEG Compression

This script captures frames from a webcam using OpenCV,
retrieves the raw image's width and height, compresses
the image to JPEG format, and also determines the size
of the decoded (compressed) image.

Author: Rujin Kim
Date: 2025-05-17
"""

import time

import cv2
from cv_bridge import CvBridge
from cv_bridge import CvBridgeError
import numpy as np
from rcl_interfaces.msg import IntegerRange
from rcl_interfaces.msg import ParameterDescriptor
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import Image
from std_msgs.msg import UInt8


class DetectTrafficLight(Node):

    def __init__(self):
        super().__init__('detect_traffic_light')
        parameter_descriptor_hue = ParameterDescriptor(
            integer_range=[IntegerRange(from_value=0, to_value=179, step=1)],
            description='Hue Value (0~179)'
        )
        parameter_descriptor_saturation_lightness = ParameterDescriptor(
            integer_range=[IntegerRange(from_value=0, to_value=255, step=1)],
            description='Saturation/Lightness Value (0~255)'
        )

        self.traffic_status = None

        self.declare_parameter(
            'red.hue_l', 0, parameter_descriptor_hue)
        self.declare_parameter(
            'red.hue_h', 179, parameter_descriptor_hue)
        self.declare_parameter(
            'red.saturation_l', 0, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'red.saturation_h', 255, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'red.lightness_l', 0, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'red.lightness_h', 255, parameter_descriptor_saturation_lightness)

        self.declare_parameter(
            'yellow.hue_l', 0, parameter_descriptor_hue)
        self.declare_parameter(
            'yellow.hue_h', 179, parameter_descriptor_hue)
        self.declare_parameter(
            'yellow.saturation_l', 0, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'yellow.saturation_h', 255, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'yellow.lightness_l', 0, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'yellow.lightness_h', 255, parameter_descriptor_saturation_lightness)

        self.declare_parameter(
            'green.hue_l', 0, parameter_descriptor_hue)
        self.declare_parameter(
            'green.hue_h', 179, parameter_descriptor_hue)
        self.declare_parameter(
            'green.saturation_l', 0, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'green.saturation_h', 255, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'green.lightness_l', 0, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'green.lightness_h', 255, parameter_descriptor_saturation_lightness)

        self.declare_parameter('is_calibration_mode', False)

        self.hue_red_l = self.get_parameter(
            'red.hue_l').get_parameter_value().integer_value
        self.hue_red_h = self.get_parameter(
            'red.hue_h').get_parameter_value().integer_value
        self.saturation_red_l = self.get_parameter(
            'red.saturation_l').get_parameter_value().integer_value
        self.saturation_red_h = self.get_parameter(
            'red.saturation_h').get_parameter_value().integer_value
        self.lightness_red_l = self.get_parameter(
            'red.lightness_l').get_parameter_value().integer_value
        self.lightness_red_h = self.get_parameter(
            'red.lightness_h').get_parameter_value().integer_value

        self.hue_yellow_l = self.get_parameter(
            'yellow.hue_l').get_parameter_value().integer_value
        self.hue_yellow_h = self.get_parameter(
            'yellow.hue_h').get_parameter_value().integer_value
        self.saturation_yellow_l = self.get_parameter(
            'yellow.saturation_l').get_parameter_value().integer_value
        self.saturation_yellow_h = self.get_parameter(
            'yellow.saturation_h').get_parameter_value().integer_value
        self.lightness_yellow_l = self.get_parameter(
            'yellow.lightness_l').get_parameter_value().integer_value
        self.lightness_yellow_h = self.get_parameter(
            'yellow.lightness_h').get_parameter_value().integer_value

        self.hue_green_l = self.get_parameter(
            'green.hue_l').get_parameter_value().integer_value
        self.hue_green_h = self.get_parameter(
            'green.hue_h').get_parameter_value().integer_value
        self.saturation_green_l = self.get_parameter(
            'green.saturation_l').get_parameter_value().integer_value
        self.saturation_green_h = self.get_parameter(
            'green.saturation_h').get_parameter_value().integer_value
        self.lightness_green_l = self.get_parameter(
            'green.lightness_l').get_parameter_value().integer_value
        self.lightness_green_h = self.get_parameter(
            'green.lightness_h').get_parameter_value().integer_value

        self.is_calibration_mode = self.get_parameter(
            'is_calibration_mode').get_parameter_value().bool_value
        if self.is_calibration_mode:
            self.add_on_set_parameters_callback(self.get_detect_traffic_light_param)

        self.sub_image_type = 'raw'
        self.pub_image_type = 'compressed'

        self.counter = 1


        self.get_logger().info('DetectTrafficLight Node Initialized,rujin')

        # if self.sub_image_type == 'compressed':
        #     self.sub_image_original = self.create_subscription(
        #         CompressedImage, '/camera/image_raw/compressed', self.get_image, 1)
        #     self.get_logger().info('CompressedImage: /camera/image_raw/compressed')
        # else:
        #     self.sub_image_original = self.create_subscription(
        #         Image, '/camera/image_raw', self.get_image, 1)
        #     self.get_logger().info('Raw Image: /camera/image_raw')

        # subscription
        self.sub_image_original = self.create_subscription(
            Image, '/camera/image_raw_2', self.get_image, 1)

        
        self.pub_image_traffic_light = self.create_publisher(
            UInt8, '/traffic_status', 1)


        if self.is_calibration_mode:
            if self.pub_image_type == 'compressed':
                self.pub_image_red_light = self.create_publisher(
                    CompressedImage, '/detect/image_output_sub1/compressed', 1)
                self.pub_image_yellow_light = self.create_publisher(
                    CompressedImage, '/detect/image_output_sub2/compressed', 1)
                self.pub_image_green_light = self.create_publisher(
                    CompressedImage, '/detect/image_output_sub3/compressed', 1)
            else:
                self.pub_image_red_light = self.create_publisher(
                    Image, '/detect/image_output_sub1', 1)
                self.pub_image_yellow_light = self.create_publisher(
                    Image, '/detect/image_output_sub2', 1)
                self.pub_image_green_light = self.create_publisher(
                    Image, '/detect/image_output_sub3', 1)

        self.cvBridge = CvBridge()
        self.cv_image = None

        self.is_image_available = False
        self.is_traffic_light_finished = False

        self.status = 0
        self.green_count = 0
        self.yellow_count = 0
        self.red_count = 0
        self.stop_count = 0
        self.off_traffic = False

        self.traffic_status_queue = [0 for i in range(8)]

        time.sleep(1)
        self.timer = self.create_timer(0.1, self.timer_callback)

    def get_detect_traffic_light_param(self, params):
        for param in params:
            if param.name == 'red.hue_l':
                self.hue_red_l = param.value
                self.get_logger().info(f'red.hue_l set to: {param.value}')
            elif param.name == 'red.hue_h':
                self.hue_red_h = param.value
                self.get_logger().info(f'red.hue_h set to: {param.value}')
            elif param.name == 'red.saturation_l':
                self.saturation_red_l = param.value
                self.get_logger().info(f'red.saturation_l set to: {param.value}')
            elif param.name == 'red.saturation_h':
                self.saturation_red_h = param.value
                self.get_logger().info(f'red.saturation_h set to: {param.value}')
            elif param.name == 'red.lightness_l':
                self.lightness_red_l = param.value
                self.get_logger().info(f'red.lightness_l set to: {param.value}')
            elif param.name == 'red.lightness_h':
                self.lightness_red_h = param.value
                self.get_logger().info(f'red.lightness_h set to: {param.value}')
            elif param.name == 'yellow.hue_l':
                self.hue_yellow_l = param.value
                self.get_logger().info(f'yellow.hue_l set to: {param.value}')
            elif param.name == 'yellow.hue_h':
                self.hue_yellow_h = param.value
                self.get_logger().info(f'yellow.hue_h set to: {param.value}')
            elif param.name == 'yellow.saturation_l':
                self.saturation_yellow_l = param.value
                self.get_logger().info(f'yellow.saturation_l set to: {param.value}')
            elif param.name == 'yellow.saturation_h':
                self.saturation_yellow_h = param.value
                self.get_logger().info(f'yellow.saturation_h set to: {param.value}')
            elif param.name == 'yellow.lightness_l':
                self.lightness_yellow_l = param.value
                self.get_logger().info(f'yellow.lightness_l set to: {param.value}')
            elif param.name == 'yellow.lightness_h':
                self.lightness_yellow_h = param.value
                self.get_logger().info(f'yellow.lightness_h set to: {param.value}')
            elif param.name == 'green.hue_l':
                self.hue_green_l = param.value
                self.get_logger().info(f'green.hue_l set to: {param.value}')
            elif param.name == 'green.hue_h':
                self.hue_green_h = param.value
                self.get_logger().info(f'green.hue_h set to: {param.value}')
            elif param.name == 'green.saturation_l':
                self.saturation_green_l = param.value
                self.get_logger().info(f'green.saturation_l set to: {param.value}')
            elif param.name == 'green.saturation_h':
                self.saturation_green_h = param.value
                self.get_logger().info(f'green.saturation_h set to: {param.value}')
            elif param.name == 'green.lightness_l':
                self.lightness_green_l = param.value
                self.get_logger().info(f'green.lightness_l set to: {param.value}')
            elif param.name == 'green.lightness_h':
                self.lightness_green_h = param.value
                self.get_logger().info(f'green.lightness_h set to: {param.value}')
        return SetParametersResult(successful=True)

    def get_image(self, image_msg):
        # Processing every 3 frames to reduce frame processing load
        if self.counter % 3 != 0:
            self.counter += 1
            return
        else:
            self.counter = 1

        if self.sub_image_type == 'compressed':
            np_arr = np.frombuffer(image_msg.data, np.uint8)
            self.cv_image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            self.get_logger().info(f'self.counter: {self.counter}')
        else:
            try:
                self.cv_image = self.cvBridge.imgmsg_to_cv2(image_msg, 'bgr8')
            except CvBridgeError as e:
                self.get_logger().error(f'CvBridge Error: {e}')
                return

        self.is_image_available = True

    def timer_callback(self):
        if self.is_image_available:
            self.find_traffic_light()

    def find_traffic_light(self):
        cv_image_mask_red = self.mask_red_traffic_light()
        cv_image_mask_red = cv2.GaussianBlur(cv_image_mask_red, (5, 5), 0)
        detect_red = self.find_circle_of_traffic_light(cv_image_mask_red, 'red')

        cv2.putText(self.cv_image, 'find_traffic_light', (1,1),cv2.FONT_HERSHEY_DUPLEX, 0.5, (255, 255, 255))

        msg_traffic_status = UInt8()
        msg_traffic_status.data = 0

        if detect_red:
            """cv2.putText(self.cv_image, 'RED', (self.point_x, self.point_y),
                        cv2.FONT_HERSHEY_DUPLEX, 0.5, (0, 0, 255))"""
            # self.traffic_status = 1
            # msg_traffic_status.data = self.traffic_status
            self.traffic_status_queue.append(-1)
            self.traffic_status_queue.pop(0)

        cv_image_mask_yellow = self.mask_yellow_traffic_light()
        cv_image_mask_yellow = cv2.GaussianBlur(cv_image_mask_yellow, (5, 5), 0)
        detect_yellow = self.find_circle_of_traffic_light(cv_image_mask_yellow, 'yellow')
        if detect_yellow:
            """cv2.putText(self.cv_image, 'YELLOW', (self.point_x, self.point_y),
                        cv2.FONT_HERSHEY_DUPLEX, 0.5, (0, 255, 255))"""
            # self.traffic_status = 2
            # msg_traffic_status.data = self.traffic_status
            self.traffic_status_queue.append(1)
            self.traffic_status_queue.pop(0)

        cv_image_mask_green = self.mask_green_traffic_light()
        cv_image_mask_green = cv2.GaussianBlur(cv_image_mask_green, (5, 5), 0)
        detect_green = self.find_circle_of_traffic_light(cv_image_mask_green, 'green')
        if detect_green:
            """cv2.putText(self.cv_image, 'GREEN', (self.point_x, self.point_y),
                        cv2.FONT_HERSHEY_DUPLEX, 0.5, (0, 255, 0))"""
            # self.traffic_status = 3
            # msg_traffic_status.data = self.traffic_status
            self.traffic_status_queue.append(1)
            self.traffic_status_queue.pop(0)

        """if self.pub_image_type == 'compressed':
            self.pub_image_traffic_light.publish(
                self.cvBridge.cv2_to_compressed_imgmsg(self.cv_image, 'jpg'))
        else:
            self.pub_image_traffic_light.publish(
                self.cvBridge.cv2_to_imgmsg(self.cv_image, 'bgr8'))"""
        traffic_status_mean = sum(self.traffic_status_queue)/10

        if traffic_status_mean < 0:
            self.get_logger().info(f'red light detected')
            msg_traffic_status.data = 1
        else:
            self.get_logger().info(f'yellow or green light detected')
            msg_traffic_status.data = 3
        
        self.pub_image_traffic_light.publish(msg_traffic_status)

    def mask_red_traffic_light(self):
        image = np.copy(self.cv_image)
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        lower_red = np.array([self.hue_red_l, self.saturation_red_l, self.lightness_red_l])
        upper_red = np.array([self.hue_red_h, self.saturation_red_h, self.lightness_red_h])

        # lower_red = np.array([self.hue_red_l, 150, self.lightness_red_l])
        # upper_red = np.array([self.hue_red_h, 255, self.lightness_red_h])

        # lower_red_2 = np.array([160, 150, self.lightness_red_l])
        # upper_red_2 = np.array([179, 255, self.lightness_red_l])

        # mask1 = cv2.inRange(hsv, lower_red, upper_red)
        # mask2 = cv2.inRange(hsv, lower_red_2, upper_red_2)

        # mask = cv2.bitwise_or(mask1, mask2)

        mask = cv2.inRange(hsv, lower_red, upper_red)

        if self.is_calibration_mode:
            if self.pub_image_type == 'compressed':
                self.pub_image_red_light.publish(
                    self.cvBridge.cv2_to_compressed_imgmsg(mask, 'jpg'))
            else:
                self.pub_image_red_light.publish(
                    self.cvBridge.cv2_to_imgmsg(mask, 'mono8'))

        mask = cv2.bitwise_not(mask)
        return mask

    def mask_yellow_traffic_light(self):
        image = np.copy(self.cv_image)
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        lower_yellow = np.array(
            [self.hue_yellow_l, self.saturation_yellow_l, self.lightness_yellow_l]
            )
        upper_yellow = np.array(
            [self.hue_yellow_h, self.saturation_yellow_h, self.lightness_yellow_h]
            )

        mask = cv2.inRange(hsv, lower_yellow, upper_yellow)

        if self.is_calibration_mode:
            if self.pub_image_type == 'compressed':
                self.pub_image_yellow_light.publish(
                    self.cvBridge.cv2_to_compressed_imgmsg(mask, 'jpg'))
            else:
                self.pub_image_yellow_light.publish(
                    self.cvBridge.cv2_to_imgmsg(mask, 'mono8'))

        mask = cv2.bitwise_not(mask)
        return mask

    def mask_green_traffic_light(self):
        image = np.copy(self.cv_image)
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        lower_green = np.array([self.hue_green_l, self.saturation_green_l, self.lightness_green_l])
        upper_green = np.array([self.hue_green_h, self.saturation_green_h, self.lightness_green_h])

        mask = cv2.inRange(hsv, lower_green, upper_green)

        if self.is_calibration_mode:
            if self.pub_image_type == 'compressed':
                self.pub_image_green_light.publish(
                    self.cvBridge.cv2_to_compressed_imgmsg(mask, 'jpg'))
            else:
                self.pub_image_green_light.publish(
                    self.cvBridge.cv2_to_imgmsg(mask, 'mono8'))

        mask = cv2.bitwise_not(mask)
        return mask

    def find_circle_of_traffic_light(self, mask, color):
        detect_result = False
        params = cv2.SimpleBlobDetector_Params()
        params.minThreshold = 0
        params.maxThreshold = 255
        params.filterByArea = True
        params.minArea = 50 
        params.maxArea = 600
        params.filterByCircularity = True
        params.minCircularity = 0.5
        params.filterByConvexity = True
        params.minConvexity = 0.7

        detector = cv2.SimpleBlobDetector_create(params)
        keypts = detector.detect(mask)

        height, width = mask.shape[:2]
        # roi_x_start = width // 2
        # roi_x_end = width
        # roi_y_start = height // 3
        # roi_y_end = 2 * height // 3
        
        roi_x_start = width//2
        roi_x_end = width
        roi_y_start = 0
        roi_y_end = height

        for i in range(len(keypts)):
            self.point_x = int(keypts[i].pt[0])
            self.point_y = int(keypts[i].pt[1])
            if roi_x_start < self.point_x < roi_x_end and roi_y_start < self.point_y < roi_y_end:
                detect_result = True
                # self.get_logger().info(f'{color} light detected')
            else:
                detect_result = False

        return detect_result
    
def nothing(x): pass

def create_trackbars():
    cv2.namedWindow('Control Panel', cv2.WINDOW_NORMAL)
    cv2.resizeWindow('Control Panel', 400, 400)

    # Yellow thresholds
    cv2.createTrackbar('Yellow H min', 'Control Panel', 15, 180, nothing)
    cv2.createTrackbar('Yellow S min', 'Control Panel', 30, 255, nothing)
    cv2.createTrackbar('Yellow V min', 'Control Panel', 220, 255, nothing)
    cv2.createTrackbar('Yellow H max', 'Control Panel', 30, 180, nothing)
    cv2.createTrackbar('Yellow S max', 'Control Panel', 255, 255, nothing)
    cv2.createTrackbar('Yellow V max', 'Control Panel', 255, 255, nothing)

    # Red thresholds
    cv2.createTrackbar('Red H min', 'Control Panel', 0, 180, nothing)
    cv2.createTrackbar('Red S min', 'Control Panel', 200, 255, nothing)
    cv2.createTrackbar('Red V min', 'Control Panel', 200, 255, nothing)
    cv2.createTrackbar('Red H max', 'Control Panel', 15, 180, nothing)
    cv2.createTrackbar('Red S max', 'Control Panel', 255, 255, nothing)
    cv2.createTrackbar('Red V max', 'Control Panel', 255, 255, nothing)

    # Green thresholds
    cv2.createTrackbar('Green H min', 'Control Panel', 30, 180, nothing)
    cv2.createTrackbar('Green S min', 'Control Panel', 200, 255, nothing)
    cv2.createTrackbar('Green V min', 'Control Panel', 200, 255, nothing)
    cv2.createTrackbar('Green H max', 'Control Panel', 80, 180, nothing)
    cv2.createTrackbar('Green S max', 'Control Panel', 255, 255, nothing)
    cv2.createTrackbar('Green V max', 'Control Panel', 255, 255, nothing)

    cv2.imshow('Control Panel', np.zeros((1, 400, 3), dtype=np.uint8))
    cv2.waitKey(1)


def update_params_from_trackbars(node):
    red_params = {
        'red.hue_l': cv2.getTrackbarPos('Red H min', 'Control Panel'),
        'red.hue_h': cv2.getTrackbarPos('Red H max', 'Control Panel'),
        'red.saturation_l': cv2.getTrackbarPos('Red S min', 'Control Panel'),
        'red.saturation_h': cv2.getTrackbarPos('Red S max', 'Control Panel'),
        'red.lightness_l': cv2.getTrackbarPos('Red V min', 'Control Panel'),
        'red.lightness_h': cv2.getTrackbarPos('Red V max', 'Control Panel'),
    }

    yellow_params = {
        'yellow.hue_l': cv2.getTrackbarPos('Yellow H min', 'Control Panel'),
        'yellow.hue_h': cv2.getTrackbarPos('Yellow H max', 'Control Panel'),
        'yellow.saturation_l': cv2.getTrackbarPos('Yellow S min', 'Control Panel'),
        'yellow.saturation_h': cv2.getTrackbarPos('Yellow S max', 'Control Panel'),
        'yellow.lightness_l': cv2.getTrackbarPos('Yellow V min', 'Control Panel'),
        'yellow.lightness_h': cv2.getTrackbarPos('Yellow V max', 'Control Panel'),
    }

    green_params = {
        'green.hue_l': cv2.getTrackbarPos('Green H min', 'Control Panel'),
        'green.hue_h': cv2.getTrackbarPos('Green H max', 'Control Panel'),
        'green.saturation_l': cv2.getTrackbarPos('Green S min', 'Control Panel'),
        'green.saturation_h': cv2.getTrackbarPos('Green S max', 'Control Panel'),
        'green.lightness_l': cv2.getTrackbarPos('Green V min', 'Control Panel'),
        'green.lightness_h': cv2.getTrackbarPos('Green V max', 'Control Panel'),
    }

    all_params = {**red_params, **yellow_params, **green_params}
    #!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Camera Frame Capture and JPEG Compression

This script captures frames from a webcam using OpenCV,
retrieves the raw image's width and height, compresses
the image to JPEG format, and also determines the size
of the decoded (compressed) image.

Author: Rujin Kim
Date: 2025-05-17
"""

import time

import cv2
from cv_bridge import CvBridge
from cv_bridge import CvBridgeError
import numpy as np
from rcl_interfaces.msg import IntegerRange
from rcl_interfaces.msg import ParameterDescriptor
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import Image
from std_msgs.msg import UInt8


class DetectTrafficLight(Node):

    def __init__(self):
        super().__init__('detect_traffic_light')
        parameter_descriptor_hue = ParameterDescriptor(
            integer_range=[IntegerRange(from_value=0, to_value=179, step=1)],
            description='Hue Value (0~179)'
        )
        parameter_descriptor_saturation_lightness = ParameterDescriptor(
            integer_range=[IntegerRange(from_value=0, to_value=255, step=1)],
            description='Saturation/Lightness Value (0~255)'
        )

        self.traffic_status = None

        self.declare_parameter(
            'red.hue_l', 0, parameter_descriptor_hue)
        self.declare_parameter(
            'red.hue_h', 179, parameter_descriptor_hue)
        self.declare_parameter(
            'red.saturation_l', 0, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'red.saturation_h', 255, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'red.lightness_l', 0, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'red.lightness_h', 255, parameter_descriptor_saturation_lightness)

        self.declare_parameter(
            'yellow.hue_l', 0, parameter_descriptor_hue)
        self.declare_parameter(
            'yellow.hue_h', 179, parameter_descriptor_hue)
        self.declare_parameter(
            'yellow.saturation_l', 0, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'yellow.saturation_h', 255, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'yellow.lightness_l', 0, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'yellow.lightness_h', 255, parameter_descriptor_saturation_lightness)

        self.declare_parameter(
            'green.hue_l', 0, parameter_descriptor_hue)
        self.declare_parameter(
            'green.hue_h', 179, parameter_descriptor_hue)
        self.declare_parameter(
            'green.saturation_l', 0, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'green.saturation_h', 255, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'green.lightness_l', 0, parameter_descriptor_saturation_lightness)
        self.declare_parameter(
            'green.lightness_h', 255, parameter_descriptor_saturation_lightness)

        self.declare_parameter('is_calibration_mode', False)

        self.hue_red_l = self.get_parameter(
            'red.hue_l').get_parameter_value().integer_value
        self.hue_red_h = self.get_parameter(
            'red.hue_h').get_parameter_value().integer_value
        self.saturation_red_l = self.get_parameter(
            'red.saturation_l').get_parameter_value().integer_value
        self.saturation_red_h = self.get_parameter(
            'red.saturation_h').get_parameter_value().integer_value
        self.lightness_red_l = self.get_parameter(
            'red.lightness_l').get_parameter_value().integer_value
        self.lightness_red_h = self.get_parameter(
            'red.lightness_h').get_parameter_value().integer_value

        self.hue_yellow_l = self.get_parameter(
            'yellow.hue_l').get_parameter_value().integer_value
        self.hue_yellow_h = self.get_parameter(
            'yellow.hue_h').get_parameter_value().integer_value
        self.saturation_yellow_l = self.get_parameter(
            'yellow.saturation_l').get_parameter_value().integer_value
        self.saturation_yellow_h = self.get_parameter(
            'yellow.saturation_h').get_parameter_value().integer_value
        self.lightness_yellow_l = self.get_parameter(
            'yellow.lightness_l').get_parameter_value().integer_value
        self.lightness_yellow_h = self.get_parameter(
            'yellow.lightness_h').get_parameter_value().integer_value

        self.hue_green_l = self.get_parameter(
            'green.hue_l').get_parameter_value().integer_value
        self.hue_green_h = self.get_parameter(
            'green.hue_h').get_parameter_value().integer_value
        self.saturation_green_l = self.get_parameter(
            'green.saturation_l').get_parameter_value().integer_value
        self.saturation_green_h = self.get_parameter(
            'green.saturation_h').get_parameter_value().integer_value
        self.lightness_green_l = self.get_parameter(
            'green.lightness_l').get_parameter_value().integer_value
        self.lightness_green_h = self.get_parameter(
            'green.lightness_h').get_parameter_value().integer_value

        self.is_calibration_mode = self.get_parameter(
            'is_calibration_mode').get_parameter_value().bool_value
        if self.is_calibration_mode:
            self.add_on_set_parameters_callback(self.get_detect_traffic_light_param)

        self.sub_image_type = 'raw'
        self.pub_image_type = 'compressed'

        self.counter = 1


        self.get_logger().info('DetectTrafficLight Node Initialized,rujin')

        # if self.sub_image_type == 'compressed':
        #     self.sub_image_original = self.create_subscription(
        #         CompressedImage, '/camera/image_raw/compressed', self.get_image, 1)
        #     self.get_logger().info('CompressedImage: /camera/image_raw/compressed')
        # else:
        #     self.sub_image_original = self.create_subscription(
        #         Image, '/camera/image_raw', self.get_image, 1)
        #     self.get_logger().info('Raw Image: /camera/image_raw')

        # subscription
        self.sub_image_original = self.create_subscription(
            Image, '/camera/image_raw_2', self.get_image, 1)

        
        self.pub_image_traffic_light = self.create_publisher(
            UInt8, '/traffic_status', 1)


        if self.is_calibration_mode:
            if self.pub_image_type == 'compressed':
                self.pub_image_red_light = self.create_publisher(
                    CompressedImage, '/detect/image_output_sub1/compressed', 1)
                self.pub_image_yellow_light = self.create_publisher(
                    CompressedImage, '/detect/image_output_sub2/compressed', 1)
                self.pub_image_green_light = self.create_publisher(
                    CompressedImage, '/detect/image_output_sub3/compressed', 1)
            else:
                self.pub_image_red_light = self.create_publisher(
                    Image, '/detect/image_output_sub1', 1)
                self.pub_image_yellow_light = self.create_publisher(
                    Image, '/detect/image_output_sub2', 1)
                self.pub_image_green_light = self.create_publisher(
                    Image, '/detect/image_output_sub3', 1)

        self.cvBridge = CvBridge()
        self.cv_image = None

        self.is_image_available = False
        self.is_traffic_light_finished = False

        self.status = 0
        self.green_count = 0
        self.yellow_count = 0
        self.red_count = 0
        self.stop_count = 0
        self.off_traffic = False

        self.traffic_status_queue = [0 for i in range(8)]

        time.sleep(1)
        self.timer = self.create_timer(0.1, self.timer_callback)

    def get_detect_traffic_light_param(self, params):
        for param in params:
            if param.name == 'red.hue_l':
                self.hue_red_l = param.value
                self.get_logger().info(f'red.hue_l set to: {param.value}')
            elif param.name == 'red.hue_h':
                self.hue_red_h = param.value
                self.get_logger().info(f'red.hue_h set to: {param.value}')
            elif param.name == 'red.saturation_l':
                self.saturation_red_l = param.value
                self.get_logger().info(f'red.saturation_l set to: {param.value}')
            elif param.name == 'red.saturation_h':
                self.saturation_red_h = param.value
                self.get_logger().info(f'red.saturation_h set to: {param.value}')
            elif param.name == 'red.lightness_l':
                self.lightness_red_l = param.value
                self.get_logger().info(f'red.lightness_l set to: {param.value}')
            elif param.name == 'red.lightness_h':
                self.lightness_red_h = param.value
                self.get_logger().info(f'red.lightness_h set to: {param.value}')
            elif param.name == 'yellow.hue_l':
                self.hue_yellow_l = param.value
                self.get_logger().info(f'yellow.hue_l set to: {param.value}')
            elif param.name == 'yellow.hue_h':
                self.hue_yellow_h = param.value
                self.get_logger().info(f'yellow.hue_h set to: {param.value}')
            elif param.name == 'yellow.saturation_l':
                self.saturation_yellow_l = param.value
                self.get_logger().info(f'yellow.saturation_l set to: {param.value}')
            elif param.name == 'yellow.saturation_h':
                self.saturation_yellow_h = param.value
                self.get_logger().info(f'yellow.saturation_h set to: {param.value}')
            elif param.name == 'yellow.lightness_l':
                self.lightness_yellow_l = param.value
                self.get_logger().info(f'yellow.lightness_l set to: {param.value}')
            elif param.name == 'yellow.lightness_h':
                self.lightness_yellow_h = param.value
                self.get_logger().info(f'yellow.lightness_h set to: {param.value}')
            elif param.name == 'green.hue_l':
                self.hue_green_l = param.value
                self.get_logger().info(f'green.hue_l set to: {param.value}')
            elif param.name == 'green.hue_h':
                self.hue_green_h = param.value
                self.get_logger().info(f'green.hue_h set to: {param.value}')
            elif param.name == 'green.saturation_l':
                self.saturation_green_l = param.value
                self.get_logger().info(f'green.saturation_l set to: {param.value}')
            elif param.name == 'green.saturation_h':
                self.saturation_green_h = param.value
                self.get_logger().info(f'green.saturation_h set to: {param.value}')
            elif param.name == 'green.lightness_l':
                self.lightness_green_l = param.value
                self.get_logger().info(f'green.lightness_l set to: {param.value}')
            elif param.name == 'green.lightness_h':
                self.lightness_green_h = param.value
                self.get_logger().info(f'green.lightness_h set to: {param.value}')
        return SetParametersResult(successful=True)

    def get_image(self, image_msg):
        # Processing every 3 frames to reduce frame processing load
        if self.counter % 3 != 0:
            self.counter += 1
            return
        else:
            self.counter = 1

        if self.sub_image_type == 'compressed':
            np_arr = np.frombuffer(image_msg.data, np.uint8)
            self.cv_image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            self.get_logger().info(f'self.counter: {self.counter}')
        else:
            try:
                self.cv_image = self.cvBridge.imgmsg_to_cv2(image_msg, 'bgr8')
            except CvBridgeError as e:
                self.get_logger().error(f'CvBridge Error: {e}')
                return

        self.is_image_available = True

    def timer_callback(self):
        if self.is_image_available:
            self.find_traffic_light()

    def find_traffic_light(self):
        cv_image_mask_red = self.mask_red_traffic_light()
        cv_image_mask_red = cv2.GaussianBlur(cv_image_mask_red, (5, 5), 0)
        detect_red = self.find_circle_of_traffic_light(cv_image_mask_red, 'red')

        cv2.putText(self.cv_image, 'find_traffic_light', (1,1),cv2.FONT_HERSHEY_DUPLEX, 0.5, (255, 255, 255))

        msg_traffic_status = UInt8()
        msg_traffic_status.data = 0

        if detect_red:
            """cv2.putText(self.cv_image, 'RED', (self.point_x, self.point_y),
                        cv2.FONT_HERSHEY_DUPLEX, 0.5, (0, 0, 255))"""
            # self.traffic_status = 1
            # msg_traffic_status.data = self.traffic_status
            self.traffic_status_queue.append(-1)
            self.traffic_status_queue.pop(0)

        cv_image_mask_yellow = self.mask_yellow_traffic_light()
        cv_image_mask_yellow = cv2.GaussianBlur(cv_image_mask_yellow, (5, 5), 0)
        detect_yellow = self.find_circle_of_traffic_light(cv_image_mask_yellow, 'yellow')
        if detect_yellow:
            """cv2.putText(self.cv_image, 'YELLOW', (self.point_x, self.point_y),
                        cv2.FONT_HERSHEY_DUPLEX, 0.5, (0, 255, 255))"""
            # self.traffic_status = 2
            # msg_traffic_status.data = self.traffic_status
            self.traffic_status_queue.append(1)
            self.traffic_status_queue.pop(0)

        cv_image_mask_green = self.mask_green_traffic_light()
        cv_image_mask_green = cv2.GaussianBlur(cv_image_mask_green, (5, 5), 0)
        detect_green = self.find_circle_of_traffic_light(cv_image_mask_green, 'green')
        if detect_green:
            """cv2.putText(self.cv_image, 'GREEN', (self.point_x, self.point_y),
                        cv2.FONT_HERSHEY_DUPLEX, 0.5, (0, 255, 0))"""
            # self.traffic_status = 3
            # msg_traffic_status.data = self.traffic_status
            self.traffic_status_queue.append(1)
            self.traffic_status_queue.pop(0)

        """if self.pub_image_type == 'compressed':
            self.pub_image_traffic_light.publish(
                self.cvBridge.cv2_to_compressed_imgmsg(self.cv_image, 'jpg'))
        else:
            self.pub_image_traffic_light.publish(
                self.cvBridge.cv2_to_imgmsg(self.cv_image, 'bgr8'))"""
        traffic_status_mean = sum(self.traffic_status_queue)/10

        if traffic_status_mean < 0:
            self.get_logger().info(f'red light detected')
            msg_traffic_status.data = 1
        else:
            self.get_logger().info(f'yellow or green light detected')
            msg_traffic_status.data = 3
        
        self.pub_image_traffic_light.publish(msg_traffic_status)

    def mask_red_traffic_light(self):
        image = np.copy(self.cv_image)
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        lower_red = np.array([self.hue_red_l, self.saturation_red_l, self.lightness_red_l])
        upper_red = np.array([self.hue_red_h, self.saturation_red_h, self.lightness_red_h])

        # lower_red = np.array([self.hue_red_l, 150, self.lightness_red_l])
        # upper_red = np.array([self.hue_red_h, 255, self.lightness_red_h])

        # lower_red_2 = np.array([160, 150, self.lightness_red_l])
        # upper_red_2 = np.array([179, 255, self.lightness_red_l])

        # mask1 = cv2.inRange(hsv, lower_red, upper_red)
        # mask2 = cv2.inRange(hsv, lower_red_2, upper_red_2)

        # mask = cv2.bitwise_or(mask1, mask2)

        mask = cv2.inRange(hsv, lower_red, upper_red)

        if self.is_calibration_mode:
            if self.pub_image_type == 'compressed':
                self.pub_image_red_light.publish(
                    self.cvBridge.cv2_to_compressed_imgmsg(mask, 'jpg'))
            else:
                self.pub_image_red_light.publish(
                    self.cvBridge.cv2_to_imgmsg(mask, 'mono8'))

        mask = cv2.bitwise_not(mask)
        return mask

    def mask_yellow_traffic_light(self):
        image = np.copy(self.cv_image)
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        lower_yellow = np.array(
            [self.hue_yellow_l, self.saturation_yellow_l, self.lightness_yellow_l]
            )
        upper_yellow = np.array(
            [self.hue_yellow_h, self.saturation_yellow_h, self.lightness_yellow_h]
            )

        mask = cv2.inRange(hsv, lower_yellow, upper_yellow)

        if self.is_calibration_mode:
            if self.pub_image_type == 'compressed':
                self.pub_image_yellow_light.publish(
                    self.cvBridge.cv2_to_compressed_imgmsg(mask, 'jpg'))
            else:
                self.pub_image_yellow_light.publish(
                    self.cvBridge.cv2_to_imgmsg(mask, 'mono8'))

        mask = cv2.bitwise_not(mask)
        return mask

    def mask_green_traffic_light(self):
        image = np.copy(self.cv_image)
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        lower_green = np.array([self.hue_green_l, self.saturation_green_l, self.lightness_green_l])
        upper_green = np.array([self.hue_green_h, self.saturation_green_h, self.lightness_green_h])

        mask = cv2.inRange(hsv, lower_green, upper_green)

        if self.is_calibration_mode:
            if self.pub_image_type == 'compressed':
                self.pub_image_green_light.publish(
                    self.cvBridge.cv2_to_compressed_imgmsg(mask, 'jpg'))
            else:
                self.pub_image_green_light.publish(
                    self.cvBridge.cv2_to_imgmsg(mask, 'mono8'))

        mask = cv2.bitwise_not(mask)
        return mask

    def find_circle_of_traffic_light(self, mask, color):
        detect_result = False
        params = cv2.SimpleBlobDetector_Params()
        params.minThreshold = 0
        params.maxThreshold = 255
        params.filterByArea = True
        params.minArea = 50 
        params.maxArea = 600
        params.filterByCircularity = True
        params.minCircularity = 0.5
        params.filterByConvexity = True
        params.minConvexity = 0.7

        detector = cv2.SimpleBlobDetector_create(params)
        keypts = detector.detect(mask)

        height, width = mask.shape[:2]
        # roi_x_start = width // 2
        # roi_x_end = width
        # roi_y_start = height // 3
        # roi_y_end = 2 * height // 3
        
        roi_x_start = width//2
        roi_x_end = width
        roi_y_start = 0
        roi_y_end = height

        for i in range(len(keypts)):
            self.point_x = int(keypts[i].pt[0])
            self.point_y = int(keypts[i].pt[1])
            if roi_x_start < self.point_x < roi_x_end and roi_y_start < self.point_y < roi_y_end:
                detect_result = True
                # self.get_logger().info(f'{color} light detected')
            else:
                detect_result = False

        return detect_result
    
def nothing(x): pass

# def create_trackbars():
#     cv2.namedWindow('Control Panel', cv2.WINDOW_NORMAL)
#     cv2.resizeWindow('Control Panel', 400, 400)

#     # Yellow thresholds
#     cv2.createTrackbar('Yellow H min', 'Control Panel', 15, 180, nothing)
#     cv2.createTrackbar('Yellow S min', 'Control Panel', 30, 255, nothing)
#     cv2.createTrackbar('Yellow V min', 'Control Panel', 220, 255, nothing)
#     cv2.createTrackbar('Yellow H max', 'Control Panel', 30, 180, nothing)
#     cv2.createTrackbar('Yellow S max', 'Control Panel', 255, 255, nothing)
#     cv2.createTrackbar('Yellow V max', 'Control Panel', 255, 255, nothing)

#     # Red thresholds
#     cv2.createTrackbar('Red H min', 'Control Panel', 0, 180, nothing)
#     cv2.createTrackbar('Red S min', 'Control Panel', 200, 255, nothing)
#     cv2.createTrackbar('Red V min', 'Control Panel', 200, 255, nothing)
#     cv2.createTrackbar('Red H max', 'Control Panel', 15, 180, nothing)
#     cv2.createTrackbar('Red S max', 'Control Panel', 255, 255, nothing)
#     cv2.createTrackbar('Red V max', 'Control Panel', 255, 255, nothing)

#     # Green thresholds
#     cv2.createTrackbar('Green H min', 'Control Panel', 30, 180, nothing)
#     cv2.createTrackbar('Green S min', 'Control Panel', 200, 255, nothing)
#     cv2.createTrackbar('Green V min', 'Control Panel', 200, 255, nothing)
#     cv2.createTrackbar('Green H max', 'Control Panel', 80, 180, nothing)
#     cv2.createTrackbar('Green S max', 'Control Panel', 255, 255, nothing)
#     cv2.createTrackbar('Green V max', 'Control Panel', 255, 255, nothing)

#     cv2.imshow('Control Panel', np.zeros((1, 400, 3), dtype=np.uint8))
#     cv2.waitKey(1)


# def update_params_from_trackbars(node):
#     global prev_params  # 전역 변수 사용

#     red_params = {
#         'red.hue_l': cv2.getTrackbarPos('Red H min', 'Control Panel'),
#         'red.hue_h': cv2.getTrackbarPos('Red H max', 'Control Panel'),
#         'red.saturation_l': cv2.getTrackbarPos('Red S min', 'Control Panel'),
#         'red.saturation_h': cv2.getTrackbarPos('Red S max', 'Control Panel'),
#         'red.lightness_l': cv2.getTrackbarPos('Red V min', 'Control Panel'),
#         'red.lightness_h': cv2.getTrackbarPos('Red V max', 'Control Panel'),
#     }

#     yellow_params = {
#         'yellow.hue_l': cv2.getTrackbarPos('Yellow H min', 'Control Panel'),
#         'yellow.hue_h': cv2.getTrackbarPos('Yellow H max', 'Control Panel'),
#         'yellow.saturation_l': cv2.getTrackbarPos('Yellow S min', 'Control Panel'),
#         'yellow.saturation_h': cv2.getTrackbarPos('Yellow S max', 'Control Panel'),
#         'yellow.lightness_l': cv2.getTrackbarPos('Yellow V min', 'Control Panel'),
#         'yellow.lightness_h': cv2.getTrackbarPos('Yellow V max', 'Control Panel'),
#     }

#     green_params = {
#         'green.hue_l': cv2.getTrackbarPos('Green H min', 'Control Panel'),
#         'green.hue_h': cv2.getTrackbarPos('Green H max', 'Control Panel'),
#         'green.saturation_l': cv2.getTrackbarPos('Green S min', 'Control Panel'),
#         'green.saturation_h': cv2.getTrackbarPos('Green S max', 'Control Panel'),
#         'green.lightness_l': cv2.getTrackbarPos('Green V min', 'Control Panel'),
#         'green.lightness_h': cv2.getTrackbarPos('Green V max', 'Control Panel'),
#     }

#     all_params = {**red_params, **yellow_params, **green_params}
#     param_list = [rclpy.parameter.Parameter(k, rclpy.Parameter.Type.INTEGER, v)
#                   for k, v in all_params.items()]
#     node.set_parameters(param_list)


def main(args=None):
    rclpy.init(args=args)
    node = DetectTrafficLight()
    # if node.is_calibration_mode:
    #     create_trackbars()  # 노드를 넘겨줌
    #     while rclpy.ok():
    #         update_params_from_trackbars(node)
    #         rclpy.spin_once(node)
    #         # 이 줄 추가
    #         cv2.imshow('Control Panel', np.zeros((1, 400, 3), dtype=np.uint8))
    #         cv2.waitKey(1)
    # else:
    #     rclpy.spin(node)

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()



def main(args=None):
    rclpy.init(args=args)
    node = DetectTrafficLight()
    if node.is_calibration_mode:
        create_trackbars()  # 노드를 넘겨줌
        while rclpy.ok():
            update_params_from_trackbars(node)
            rclpy.spin_once(node)
            # 이 줄 추가
            cv2.imshow('Control Panel', np.zeros((1, 400, 3), dtype=np.uint8))
            cv2.waitKey(1)
    else:
        rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
