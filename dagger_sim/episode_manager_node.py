#!/usr/bin/env python3
"""
episode_manager_node.py

한 "에피소드"의 생명주기를 관리한다:
  1. config/episode_layouts.yaml 에서 미리 만들어둔 배치 패턴 중 하나를 무작위 선택
  2. 그 패턴대로 장애물들을 Gazebo set_pose 서비스로 재배치
  3. 드론: disarm -> pose 리셋 -> arm -> GUIDED 모드 재진입
  4. 목표 pose를 /episode/goal_pose 로 발행 (goal_vector_node가 구독)
  5. ros2 bag record 시작
  6. 종료 조건(충돌 / 목표 도달 / 타임아웃) 감시 -> 종료 시 bag 정지 + 결과 로그 + 다음 에피소드 시작

주의: 1단계는 "사전 정의된 배치 패턴 중 랜덤 선택"까지만 구현.
완전 런타임 랜덤화(장애물 개수/위치 자체를 매번 새로 생성)는 파이프라인이
안정화된 다음 단계에서 붙이기로 한 부분이라 여기서는 다루지 않음.
"""

import csv
import math
import os
import random
import subprocess
import time
import yaml

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, Float32MultiArray
from mavros_msgs.srv import CommandBool, SetMode


def yaw_to_quaternion(yaw):
    """yaw(rad)만 있는 회전을 쿼터니언으로 변환 (roll=pitch=0 가정)"""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class EpisodeManagerNode(Node):
    def __init__(self):
        super().__init__('episode_manager_node')

        self.declare_parameter('layouts_config_path', '')  # config/episode_layouts.yaml
        self.declare_parameter('world_name', 'default')
        self.declare_parameter('drone_entity_name', 'iris')  # gazebo 모델 이름
        self.declare_parameter('goal_topic', '/episode/goal_pose')
        self.declare_parameter('collision_topic', '/episode/collision')
        self.declare_parameter('distance_bearing_topic', '/goal/distance_bearing')
        self.declare_parameter('bag_output_dir', '/mnt/nvme/bags')
        self.declare_parameter('bag_topics', [
            '/camera/image_raw',
            '/camera/depth/image_raw',
            '/aruco/local_position/pose',
            '/goal/relative_vector_body',
            '/teleop/cmd_vel_label',
        ])
        self.declare_parameter('episode_timeout_sec', 60.0)
        self.declare_parameter('goal_reach_threshold_m', 0.5)
        self.declare_parameter('set_pose_service', '')  # 비워두면 /world/{world_name}/set_pose 자동 생성
        self.declare_parameter('gz_service_timeout_ms', 2000)
        self.declare_parameter('record_bag', True)  # 파이프라인 디버깅 중엔 false로 (디스크 아낌)

        p = self.get_parameter
        self.world_name = p('world_name').value
        self.drone_entity_name = p('drone_entity_name').value
        self.goal_topic = p('goal_topic').value
        self.bag_output_dir = p('bag_output_dir').value
        self.bag_topics = list(p('bag_topics').value)
        self.episode_timeout = p('episode_timeout_sec').value
        self.goal_reach_threshold = p('goal_reach_threshold_m').value
        self.gz_timeout_ms = p('gz_service_timeout_ms').value
        self.record_bag = p('record_bag').value

        set_pose_srv_name = p('set_pose_service').value
        if not set_pose_srv_name:
            # /blocking 버전 사용: 물리 스텝에 실제로 반영된 후 응답이 오므로
            # "재배치 -> 바로 arm" 같은 순서에서 race condition을 피할 수 있음
            set_pose_srv_name = f'/world/{self.world_name}/set_pose/blocking'
        self.set_pose_service = set_pose_srv_name

        layouts_path = p('layouts_config_path').value
        if not layouts_path:
            self.get_logger().error('layouts_config_path 파라미터가 비어 있습니다.')
            self.layouts = []
        else:
            with open(layouts_path, 'r') as f:
                self.layouts = yaml.safe_load(f).get('layouts', [])
            self.get_logger().info(f'{len(self.layouts)}개 배치 패턴 로드 완료')

        # ---- 서비스 클라이언트 ----
        # set_pose는 gz-transport 네이티브 서비스라 ROS2 서비스 클라이언트가 아니라
        # `gz service` CLI를 subprocess로 호출한다 (call_set_pose 참고).
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_client = self.create_client(SetMode, '/mavros/set_mode')

        # ---- pub/sub ----
        self.pub_goal = self.create_publisher(PoseStamped, self.goal_topic, 10)
        self.sub_collision = self.create_subscription(
            Bool, p('collision_topic').value, self.collision_cb, 10)
        self.sub_db = self.create_subscription(
            Float32MultiArray, p('distance_bearing_topic').value, self.distance_bearing_cb, 10)

        # ---- 상태 ----
        self.bag_process = None
        self.episode_active = False
        self.episode_start_time = None
        self.last_distance = None
        self.collision_flag = False
        self.episode_count = 0

        self.result_log_path = os.path.join(self.bag_output_dir, 'episode_results.csv')
        os.makedirs(self.bag_output_dir, exist_ok=True)
        if not os.path.exists(self.result_log_path):
            with open(self.result_log_path, 'w', newline='') as f:
                csv.writer(f).writerow(['episode_id', 'layout_id', 'result', 'duration_sec', 'bag_path'])

        # 감시 타이머 (5Hz면 충분)
        self.watch_timer = self.create_timer(0.2, self.watch_cb)

        self.get_logger().info('episode_manager_node started. start_episode() 호출 대기 중.')

        # 노드 기동 후 바로 첫 에피소드 시작하고 싶으면 아래 주석 해제
        # self.start_episode()

    # ------------------------------------------------------------------
    # 에피소드 시작
    # ------------------------------------------------------------------
    def start_episode(self):
        if not self.layouts:
            self.get_logger().error('배치 패턴이 없어 에피소드를 시작할 수 없습니다.')
            return

        layout = random.choice(self.layouts)
        self.current_layout = layout
        self.episode_count += 1

        self.apply_layout(layout)
        self.reset_drone(layout['start_pose'])
        self.publish_goal(layout['goal_pose'])

        self.collision_flag = False
        self.last_distance = None
        self.episode_start_time = time.time()
        self.episode_active = True

        self.start_bag_recording()

        self.get_logger().info(
            f"에피소드 #{self.episode_count} 시작 (layout={layout.get('id', '?')})"
        )

    def apply_layout(self, layout):
        for obstacle in layout.get('obstacles', []):
            self.call_set_pose(obstacle['entity_name'], obstacle['pose'])

    def reset_drone(self, start_pose):
        # 1) disarm
        self.call_arm(False)
        time.sleep(0.3)
        # 2) 위치 리셋
        self.call_set_pose(self.drone_entity_name, start_pose)
        time.sleep(0.3)
        # 3) GUIDED 모드 전환 + arm
        self.call_set_mode('GUIDED')
        time.sleep(0.2)
        self.call_arm(True)

    def publish_goal(self, goal_pose):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.pose.position.x = float(goal_pose['x'])
        msg.pose.position.y = float(goal_pose['y'])
        msg.pose.position.z = float(goal_pose['z'])
        msg.pose.orientation.w = 1.0
        self.pub_goal.publish(msg)

    def start_bag_recording(self):
        if not self.record_bag:
            self.get_logger().info('record_bag=False: bag 녹화 건너뜀 (디버깅 모드)')
            self.bag_process = None
            self.current_bag_path = None
            return

        bag_path = os.path.join(self.bag_output_dir, f'episode_{self.episode_count:04d}_{int(time.time())}')
        cmd = [
            'ros2', 'bag', 'record', '-o', bag_path, '--storage', 'mcap',
            '--compression-mode', 'file', '--compression-format', 'zstd',
        ] + self.bag_topics
        self.bag_process = subprocess.Popen(cmd)
        self.current_bag_path = bag_path

    # ------------------------------------------------------------------
    # 감시 / 종료 조건
    # ------------------------------------------------------------------
    def collision_cb(self, msg: Bool):
        if msg.data:
            self.collision_flag = True

    def distance_bearing_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 1:
            self.last_distance = msg.data[0]

    def watch_cb(self):
        if not self.episode_active:
            return

        elapsed = time.time() - self.episode_start_time

        if self.collision_flag:
            self.end_episode('collision', elapsed)
            return

        if self.last_distance is not None and self.last_distance < self.goal_reach_threshold:
            self.end_episode('success', elapsed)
            return

        if elapsed > self.episode_timeout:
            self.end_episode('timeout', elapsed)
            return

    def end_episode(self, result, duration):
        self.episode_active = False
        if self.bag_process is not None:
            self.bag_process.terminate()
            self.bag_process.wait(timeout=5.0)
            self.bag_process = None

        with open(self.result_log_path, 'a', newline='') as f:
            csv.writer(f).writerow([
                self.episode_count,
                self.current_layout.get('id', '?'),
                result,
                round(duration, 2),
                self.current_bag_path,
            ])

        self.get_logger().info(f'에피소드 #{self.episode_count} 종료: {result} ({duration:.1f}s)')

        # 다음 에피소드 자동 시작
        self.start_episode()

    # ------------------------------------------------------------------
    # 서비스 호출 헬퍼
    # ------------------------------------------------------------------
    def call_set_pose(self, entity_name, pose_dict):
        """gz-transport 네이티브 /world/<world>/set_pose 서비스를 CLI로 호출.

        이 서비스는 ROS2 서비스가 아니라 Gazebo Transport 서비스라서
        ros_gz_bridge의 서비스 브릿지 설정 없이도 `gz service` 커맨드로 직접
        호출할 수 있다. 대신 `gz` 바이너리가 PATH에 있어야 하고, 월드가 실행
        중이어야 한다.
        """
        x = float(pose_dict['x'])
        y = float(pose_dict['y'])
        z = float(pose_dict['z'])
        yaw = float(pose_dict.get('yaw', 0.0))
        qx, qy, qz, qw = yaw_to_quaternion(yaw)

        req_str = (
            f'name: "{entity_name}" '
            f'position: {{x: {x}, y: {y}, z: {z}}} '
            f'orientation: {{x: {qx}, y: {qy}, z: {qz}, w: {qw}}}'
        )

        cmd = [
            'gz', 'service', '-s', self.set_pose_service,
            '--reqtype', 'gz.msgs.Pose',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', str(self.gz_timeout_ms),
            '--req', req_str,
        ]

        try:
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=self.gz_timeout_ms / 1000.0 + 1.0)
            if result.returncode != 0:
                self.get_logger().error(
                    f'set_pose 실패 ({entity_name}): {result.stderr.strip()}'
                )
        except subprocess.TimeoutExpired:
            self.get_logger().error(f'set_pose 타임아웃 ({entity_name}). 월드/서비스 이름을 확인하세요: {self.set_pose_service}')
        except FileNotFoundError:
            self.get_logger().error("'gz' 커맨드를 찾을 수 없습니다. PATH에 Gazebo CLI가 있는지 확인하세요.")

    def call_arm(self, value: bool):
        if not self.arm_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('/mavros/cmd/arming 서비스를 찾을 수 없습니다.')
            return
        req = CommandBool.Request()
        req.value = value
        future = self.arm_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

    def call_set_mode(self, mode: str):
        if not self.mode_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('/mavros/set_mode 서비스를 찾을 수 없습니다.')
            return
        req = SetMode.Request()
        req.custom_mode = mode
        future = self.mode_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)


def main(args=None):
    rclpy.init(args=args)
    node = EpisodeManagerNode()
    node.start_episode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.bag_process is not None:
            node.bag_process.terminate()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()