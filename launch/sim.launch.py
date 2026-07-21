"""
sim.launch.py

이 launch 파일은 다음을 묶어서 실행한다:
  1. Gazebo <-> ROS2 카메라 토픽 브릿지 (ros_gz_bridge)
  2. sim_teleop_node
  3. aruco_localizer_node
  4. goal_vector_node
  5. episode_manager_node

전제:
  - Gazebo(gz sim) + ArduPilot SITL + mavros는 이미 별도로 켜져 있다고 가정
  - world 이름은 room_template (arg로 바꿀 수 있음)
  - 드론 entity 이름은 iris_with_depth_camera (gz topic -l 로 확인된 실제 이름)

사용법:
  ros2 launch dagger_sim sim.launch.py
  ros2 launch dagger_sim sim.launch.py world_name:=other_world
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('dagger_sim')

    # ---- 런치 인자 ----
    world_name_arg = DeclareLaunchArgument(
        'world_name', default_value='room_template',
        description='Gazebo 월드 이름 (gz service -l 로 확인한 이름)'
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='시뮬레이션 시간 사용 여부 (실기체 이식 시 false로 변경)'
    )
    drone_entity_name_arg = DeclareLaunchArgument(
        'drone_entity_name', default_value='iris_with_depth_camera',
        description='Gazebo 안에서 드론 모델의 entity 이름 (gz topic -l 로 확인됨)'
    )

    bag_output_dir_arg = DeclareLaunchArgument(
        'bag_output_dir', default_value=os.path.join(os.path.expanduser('~'), 'dagger_bags'),
        description='rosbag 저장 경로 (NVMe 장착 전까지는 홈 디렉토리 사용)'
    )
    record_bag_arg = DeclareLaunchArgument(
        'record_bag', default_value='true',
        description='true면 에피소드마다 bag 녹화. 파이프라인 디버깅 중엔 false 권장 (디스크 절약)'
    )

    world_name = LaunchConfiguration('world_name')
    use_sim_time = LaunchConfiguration('use_sim_time')
    drone_entity_name = LaunchConfiguration('drone_entity_name')
    bag_output_dir = LaunchConfiguration('bag_output_dir')
    record_bag = LaunchConfiguration('record_bag')

    # ---- config 파일 경로 ----
    marker_map_path = os.path.join(pkg_share, 'config', 'marker_map.yaml')
    episode_layouts_path = os.path.join(pkg_share, 'config', 'episode_layouts.yaml')

    # ---- 1. 카메라 gz <-> ROS2 브릿지 ----
    # gz topic -l 로 확인된 실제 토픽명(/color_camera, /camera_info, /depth_camera)을
    # remappings로 우리 노드들이 기대하는 이름(/camera/image_raw 등)으로 republish 한다.
    camera_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='camera_bridge',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '/color_camera@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/depth_camera@sensor_msgs/msg/Image[gz.msgs.Image',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        remappings=[
            ('/color_camera', '/camera/image_raw'),
            ('/camera_info', '/camera/camera_info'),
            ('/depth_camera', '/camera/depth/image_raw'),
        ],
    )

    # ---- 2. sim_teleop_node ----
    sim_teleop_node = Node(
        package='dagger_sim',
        executable='sim_teleop_node',
        name='sim_teleop_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'rc_topic': '/joystick/rc_in',
            # RC 채널 매핑/데드존/워치독은 필요시 여기서 오버라이드
            # 'deadzone_pwm': 30,
            # 'watchdog_timeout_sec': 0.5,
        }],
    )

    # ---- 3. aruco_localizer_node ----
    aruco_localizer_node = Node(
        package='dagger_sim',
        executable='aruco_localizer_node',
        name='aruco_localizer_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'marker_map_path': marker_map_path,
        }],
    )

    # ---- 4. goal_vector_node ----
    # 시뮬레이션 단계이므로 pose_topic은 aruco 쪽, 나중에 실기체 이식 시
    # pose_topic='/mavros/local_position/pose', pose_msg_type='pose_stamped' 로만 바꾸면 됨
    goal_vector_node = Node(
        package='dagger_sim',
        executable='goal_vector_node',
        name='goal_vector_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'pose_topic': '/aruco/local_position/pose',
            'pose_msg_type': 'pose_with_covariance',
        }],
    )

    # ---- 5. episode_manager_node ----
    episode_manager_node = Node(
        package='dagger_sim',
        executable='episode_manager_node',
        name='episode_manager_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'world_name': world_name,
            'drone_entity_name': drone_entity_name,
            'layouts_config_path': episode_layouts_path,
            'bag_output_dir': bag_output_dir,
            'record_bag': record_bag,
        }],
    )

    return LaunchDescription([
        world_name_arg,
        use_sim_time_arg,
        drone_entity_name_arg,
        bag_output_dir_arg,
        record_bag_arg,
        camera_bridge_node,
        sim_teleop_node,
        aruco_localizer_node,
        goal_vector_node,
        episode_manager_node,
    ])