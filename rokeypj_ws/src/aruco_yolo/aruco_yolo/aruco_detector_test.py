import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from aruco_msgs.msg import MarkerArray, Marker

class ArucoDetectorNode(Node):
    def __init__(self):
        super().__init__('aruco_detector_node')

        self.bridge = CvBridge()

        # YAML 파일로부터 카메라 파라미터 로드
        self.camera_matrix, self.dist_coeffs = self.load_camera_parameters('calibration_params.yaml')

        # ArUco 설정
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
        self.aruco_params = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
        self.marker_size = 50  # mm

        self.marker_3d_edges = np.array([
            [0, 0, 0],
            [0, self.marker_size, 0],
            [self.marker_size, self.marker_size, 0],
            [self.marker_size, 0, 0]
        ], dtype='float32').reshape((4, 1, 3))

        # 이미지 구독자 생성
        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        self.marker_publisher = self.create_publisher(MarkerArray, '/detected_markers', 10)

        self.get_logger().info("✅ ArUco 마커 탐지 노드 시작")

    def load_camera_parameters(self, yaml_file_name):
        package_share_directory = get_package_share_directory('aruco_yolo')
        yaml_path = os.path.join(package_share_directory, 'config', yaml_file_name)

        with open(yaml_path, 'r') as f:
            data = yaml.safe_load(f)

        camera_matrix = np.array(data["camera_matrix"]["data"], dtype=np.float32).reshape(3, 3)
        dist_coeffs = np.array(data["distortion_coefficients"]["data"], dtype=np.float32)

        self.get_logger().info("📂 YAML로부터 카메라 파라미터 로드 완료")
        return camera_matrix, dist_coeffs
    
    def rotationMatrixToEulerAngles(self, R):
        sy = np.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
        singular = sy < 1e-6

        if not singular:
            x = np.arctan2(R[2, 1], R[2, 2])  # roll
            y = np.arctan2(-R[2, 0], sy)      # pitch
            z = np.arctan2(R[1, 0], R[0, 0])  # yaw
        else:
            x = np.arctan2(-R[1, 2], R[1, 1])
            y = np.arctan2(-R[2, 0], sy)
            z = 0

        return np.degrees(z), np.degrees(y), np.degrees(x)  # yaw, pitch, roll


    def image_callback(self, msg):
        self.get_logger().info("✅ ArUco 마커 탐지 노드 시작2")
        marker_initial_id = 255

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        frame_undistorted = cv2.undistort(frame, self.camera_matrix, self.dist_coeffs)
        h,w,c = frame.shape
        corners, ids, _ = self.detector.detectMarkers(frame_undistorted)
        self.get_logger().info("✅ ArUco 마커 탐지 노드 시작3")
        if corners:
            self.get_logger().info("✅ ArUco 마커 탐지 노드 시작4")
            for idx, corner in enumerate(corners):
                self.get_logger().info("✅ ArUco 마커 탐지 노드 시작5")
                corner = np.array(corner).reshape((4, 2))
                ret, rvec, tvec = cv2.solvePnP(
                    self.marker_3d_edges, corner, self.camera_matrix, self.dist_coeffs
                )
                if ret:
                    self.get_logger().info("✅ ArUco 마커 탐지 노드 시작6")
                    x, y, z = [round(t, 2) for t in tvec.flatten()]
                    rx, ry, rz = [round(np.rad2deg(r), 2) for r in rvec.flatten()]

                    # x = w+x
                    # y = h+y

                    pos_text = f"Pos: ({x}, {y}, {z})mm"
                    rot_text = f"Rot: ({rx}, {ry}, {rz})deg"

                    cv2.putText(frame_undistorted, pos_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
                    cv2.putText(frame_undistorted, rot_text, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
                    cv2.drawFrameAxes(frame_undistorted, self.camera_matrix, self.dist_coeffs, rvec, tvec, self.marker_size / 2)

                    rot_mat, _ = cv2.Rodrigues(rvec)
                    yaw, pitch, roll = self.rotationMatrixToEulerAngles(rot_mat)

                    marker_array_msg = MarkerArray()

                    marker_msg = Marker()
                    marker_msg.id = int(marker_initial_id)
                    
                    marker_msg.id = int(ids[idx])
                    marker_msg.pose.pose.position.x = x
                    marker_msg.pose.pose.position.y = y
                    marker_msg.pose.pose.position.z = z                                                                                          
                    marker_msg.pose.pose.orientation.x = roll
                    marker_msg.pose.pose.orientation.y = pitch
                    marker_msg.pose.pose.orientation.z = yaw

                    marker_array_msg.markers.append(marker_msg)
                    self.marker_publisher.publish(marker_array_msg)
                    self.get_logger().info("✅ ArUco 마커 탐지 노드 시작7")
        cv2.imshow("Aruco Marker Detection", frame_undistorted)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
