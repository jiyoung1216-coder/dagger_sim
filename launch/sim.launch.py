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
    (지금까지 워크플로우가 그렇게 되어 있으므로 여기서는 따로 켜지 않음.
     한 런치로 합치고 싶으면 나중에 IncludeLaunchDescription으로 추가하면 됨)
  - world 이름은 room_template (arg로 바꿀 수 있음)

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
        'drone_entity_name', default_value='iris',
        description='Gazebo 안에서 드론 모델의 entity 이름'
    )

    world_name = LaunchConfiguration('world_name')
    use_sim_time = LaunchConfiguration('use_sim_time')
    drone_entity_name = LaunchConfiguration('drone_entity_name')

    # ---- config 파일 경로 ----
    marker_map_path = os.path.join(pkg_share, 'config', 'marker_map.yaml')
    episode_layouts_path = os.path.join(pkg_share, 'config', 'episode_layouts.yaml')

    # ---- 1. 카메라 gz <-> ROS2 브릿지 ----
    # 실제 카메라 SDF의 gz 토픽명이 다르면 아래 좌변(gz 쪽)을 맞춰서 고쳐야 함.
    # 우변(ROS2 쪽) 토픽명은 우리 노드들의 기본 파라미터(image_topic 등)와 일치시켜둠.
    camera_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='camera_bridge',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/camera/depth/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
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
            # RC 채널 매핑/데드존/워치독은 필요시 여기서 오버라이드
            # 'rc_topic': '/mavros/rc/in',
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
        }],
    )

    return LaunchDescription([
        world_name_arg,
        use_sim_time_arg,
        drone_entity_name_arg,
        camera_bridge_node,
        sim_teleop_node,
        aruco_localizer_node,
        goal_vector_node,
        episode_manager_node,
    ])