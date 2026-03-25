from launch import LaunchDescription
from launch_ros.actions import Node, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import ThisLaunchFileDir
from ament_index_python.packages import get_package_share_directory
import os
def generate_launch_description():
    # 경로들 정의
    bringup_dir = get_package_share_directory('turtlebot3_manipulation_bringup')
    moveit_dir = get_package_share_directory('turtlebot3_manipulation_moveit_config')
    camera_dir = get_package_share_directory('turtlebot3_autorace_camera')
    detect_dir = get_package_share_directory('turtlebot3_autorace_detect')
    mission_dir = get_package_share_directory('turtlebot3_autorace_mission')
    return LaunchDescription([
        # # Manipulation Bringup
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(
        #         os.path.join(bringup_dir, 'launch', 'hardware.launch.py')
        #     )
        # ),
        # # MoveIt Bringup
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(
        #         os.path.join(moveit_dir, 'launch', 'moveit_core.launch.py')
        #     )
        # ),
        # Camera 1
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(camera_dir, 'launch', 'camera.launch.py')
            ),
            launch_arguments={'video_port': '0'}.items()
        ),
        # Camera 2
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(camera_dir, 'launch', 'camera_2.launch.py')
            ),
            launch_arguments={'video_port': '2'}.items()
        ),
        # Intrinsic Calibration
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(camera_dir, 'launch', 'intrinsic_camera_calibration.launch.py')
            )
        ),
        # Extrinsic Calibration
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(camera_dir, 'launch', 'extrinsic_camera_calibration.launch.py')
            )
        ),
        # Lane Detection
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(detect_dir, 'launch', 'detect_lane.launch.py')
            )
        ),
        # Traffic Light Detection
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(detect_dir, 'launch', 'detect_traffic_light.launch.py')
            )
        ),
        # # Lane Control
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(
        #         os.path.join(mission_dir, 'launch', 'control_lane.launch.py')
        #     )
        # ),
    ])