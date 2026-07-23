#!/usr/bin/env python3
"""
episode_manager_node.py

한 "에피소드"의 생명주기를 관리한다:
  1. config/episode_layouts.yaml 에서 미리 만들어둔 배치 패턴 중 하나를 무작위 선택
  2. 그 패턴대로 장애물들을 Gazebo set_pose 서비스로 재배치
  3. 드론: disarm -> pose 리셋 -> teleop 비활성화 -> GUIDED 모드 재진입 -> arm
     -> takeoff -> 목표 고도 도달 대기 -> teleop 활성화
  4. 목표 pose를 /episode/goal_pose 로 발행 (goal_vector_node가 구독)
  5. ros2 bag record 시작
  6. 종료 조건(충돌 / 목표 도달 / 타임아웃) 감시 -> 종료 시 bag 정지 + 결과 로그 + 다음 에피소드 시작

주의: 1단계는 "사전 정의된 배치 패턴 중 랜덤 선택"까지만 구현.
완전 런타임 랜덤화(장애물 개수/위치 자체를 매번 새로 생성)는 파이프라인이
안정화된 다음 단계에서 붙이기로 한 부분이라 여기서는 다루지 않음.

2026-07-22 수정 내역:
  - takeoff 단계 없이 arm만 하고 끝났던 문제 수정: /mavros/cmd/takeoff 호출 +
    /mavros/local_position/pose로 목표 고도 도달을 폴링하는 로직 추가.
  - sim_teleop_node가 이륙 시퀀스 중에도 계속 velocity setpoint(특히 vz=0)를
    발행해서 NAV_TAKEOFF와 경합하던 문제 수정: /teleop/enabled 토픽으로
    이륙 완료 전까지 sim_teleop_node의 발행 자체를 억제.
  - call_arm() / call_set_mode()가 서비스 응답(success)을 무시하고 무조건
    다음 단계로 진행하던 버그 수정: 이제 실패 시 로그를 남기고 False를 반환하며,
    arm은 실패 시 짧게 재시도한다 (EKF가 아직 GPS 기반 위치추정을 확정하지
    못해 "Need Position Estimate"로 거부되는 경우 대응).
  - end_episode()에서 bag_process.wait(timeout=5.0)이 TimeoutExpired를
    던지면 그대로 노드가 죽던 버그 수정: 타임아웃 시 kill()로 강제 종료.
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
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, Float32MultiArray
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL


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
        self.declare_parameter('local_pose_topic', '/mavros/local_position/pose')
        self.declare_parameter('teleop_enable_topic', '/teleop/enabled')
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

        # ---- arm / takeoff 관련 ----
        # SITL 부팅 직후 EKF가 GPS 기반 위치추정을 확정("EKF3 IMU0/1 is using GPS")
        # 하는 데 30~40초 가까이 걸리는 경우가 흔하다. 재시도 예산이 짧으면
        # (예: 10초) 항상 시간 초과로 실패 처리되니 넉넉히 잡는다
        # (60회 x 2초 = 최대 120초).
        self.declare_parameter('arm_retry_count', 60)
        self.declare_parameter('arm_retry_interval_sec', 2.0)
        self.declare_parameter('takeoff_altitude_default_m', 1.0)
        self.declare_parameter('takeoff_reach_threshold_m', 0.15)
        self.declare_parameter('takeoff_timeout_sec', 15.0)
        self.declare_parameter('takeoff_poll_interval_sec', 0.2)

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

        self.arm_retry_count = p('arm_retry_count').value
        self.arm_retry_interval = p('arm_retry_interval_sec').value
        self.takeoff_altitude_default = p('takeoff_altitude_default_m').value
        self.takeoff_reach_threshold = p('takeoff_reach_threshold_m').value
        self.takeoff_timeout = p('takeoff_timeout_sec').value
        self.takeoff_poll_interval = p('takeoff_poll_interval_sec').value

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
        self.takeoff_client = self.create_client(CommandTOL, '/mavros/cmd/takeoff')

        # ---- pub/sub ----
        self.pub_goal = self.create_publisher(PoseStamped, self.goal_topic, 10)
        self.pub_teleop_enable = self.create_publisher(Bool, p('teleop_enable_topic').value, 10)
        self.sub_collision = self.create_subscription(
            Bool, p('collision_topic').value, self.collision_cb, 10)
        self.sub_db = self.create_subscription(
            Float32MultiArray, p('distance_bearing_topic').value, self.distance_bearing_cb, 10)
        self.sub_local_pose = self.create_subscription(
            PoseStamped, p('local_pose_topic').value, self.local_pose_cb, qos_profile_sensor_data)

        # ---- 상태 ----
        self.bag_process = None
        self.episode_active = False
        self.episode_start_time = None
        self.last_distance = None
        self.collision_flag = False
        self.episode_count = 0
        self.current_altitude = None

        self.result_log_path = os.path.join(self.bag_output_dir, 'episode_results.csv')
        os.makedirs(self.bag_output_dir, exist_ok=True)
        if not os.path.exists(self.result_log_path):
            with open(self.result_log_path, 'w', newline='') as f:
                csv.writer(f).writerow(['episode_id', 'layout_id', 'result', 'duration_sec', 'bag_path'])

        # 이륙 시퀀스 진행 중에는 episode watchdog(타임아웃/충돌/도달 감시)가
        # 끼어들지 않도록 별도 플래그로 구분한다.
        self.takeoff_in_progress = False

        # 감시 타이머 (5Hz면 충분)
        self.watch_timer = self.create_timer(0.2, self.watch_cb)

        # 시작 시 teleop은 반드시 비활성 상태로 둔다 (첫 에피소드의 이륙 시퀀스 보호)
        self.pub_teleop_enable.publish(Bool(data=False))

        self.get_logger().info('episode_manager_node started. start_episode() 호출 대기 중.')

        # 노드 기동 후 바로 첫 에피소드 시작하고 싶으면 아래 주석 해제
        # self.start_episode()

    def local_pose_cb(self, msg: PoseStamped):
        self.current_altitude = msg.pose.position.z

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

        ok = self.reset_drone(layout['start_pose'])
        if not ok:
            self.reset_failure_count = getattr(self, 'reset_failure_count', 0) + 1
            self.get_logger().error(
                f"에피소드 #{self.episode_count} 준비 실패 (arm/takeoff 실패, "
                f"연속 {self.reset_failure_count}회) - 재시도합니다."
            )
            # 실패 직후 곧바로 다시 순간이동(set_pose)을 걸면 EKF가 재수렴할
            # 틈도 없이 계속 GPS Glitch/Failsafe를 유발하는 악순환에 빠진다.
            # 연속 실패 횟수에 비례해 대기 시간을 늘려서(backoff) EKF가
            # 안정될 여유를 준다.
            backoff = min(5.0 + 2.0 * self.reset_failure_count, 30.0)
            if self.reset_failure_count >= 5:
                self.get_logger().error(
                    f"연속 {self.reset_failure_count}회 실패 - SITL/EKF 상태를 "
                    f"수동으로 점검해야 할 수 있습니다 (MavProxy 콘솔의 PreArm/EKF 로그 확인). "
                    f"{backoff:.0f}초 대기 후에도 계속 재시도합니다."
                )
            time.sleep(backoff)
            self.start_episode()
            return

        self.reset_failure_count = 0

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
        """드론을 시작 pose로 리셋하고 arm + takeoff까지 완료시킨다.

        반환값: 전체 시퀀스가 성공했으면 True, 중간에 실패했으면 False.
        """
        self.takeoff_in_progress = True

        # 이륙 시퀀스 동안은 sim_teleop_node의 setpoint 발행을 완전히 막는다
        # (그렇지 않으면 vz=0 hover 명령이 NAV_TAKEOFF 상승 목표를 덮어써서
        #  이륙이 무산된다).
        self.pub_teleop_enable.publish(Bool(data=False))

        # 1) disarm
        self.call_arm(False)
        time.sleep(0.3)

        # 2) 위치 리셋
        # 순간이동(set_pose) 직후에는 ArduPilot EKF 입장에서 GPS/IMU 값이
        # 불연속적으로 튀어보여서 "GPS Glitch"로 오인하고 EKF Failsafe(LAND
        # 강제전환)까지 갈 수 있다. 재수렴할 시간을 충분히 준다.
        self.call_set_pose(self.drone_entity_name, start_pose)
        time.sleep(2.0)

        # 3) GUIDED 모드 전환
        if not self.call_set_mode('GUIDED'):
            self.get_logger().error('GUIDED 모드 전환 실패')
            self.takeoff_in_progress = False
            return False
        time.sleep(0.2)

        # 4) arm (EKF가 아직 GPS 기반 위치추정을 확정하지 못했으면
        #    "Need Position Estimate"로 거부될 수 있어 재시도한다)
        if not self.arm_with_retry():
            self.get_logger().error('arm 실패 (재시도 소진)')
            self.takeoff_in_progress = False
            return False

        # 5) takeoff
        target_altitude = float(start_pose.get('z', self.takeoff_altitude_default))
        if not self.call_takeoff(target_altitude):
            self.get_logger().error('takeoff 서비스 호출 실패')
            self.takeoff_in_progress = False
            return False

        # 6) 목표 고도 도달 대기
        if not self.wait_for_takeoff_altitude(target_altitude):
            self.get_logger().error('takeoff 고도 도달 확인 실패 (timeout)')
            self.takeoff_in_progress = False
            return False

        # 7) 이제 조종 입력을 반영하기 시작
        self.pub_teleop_enable.publish(Bool(data=True))
        self.takeoff_in_progress = False
        self.get_logger().info(f'이륙 완료 (목표 고도={target_altitude:.2f}m)')
        return True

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
        if not self.episode_active or self.takeoff_in_progress:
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

        # 다음 에피소드의 이륙 시퀀스가 시작되기 전까지 조종 입력을 끊어둔다.
        self.pub_teleop_enable.publish(Bool(data=False))

        if self.bag_process is not None:
            self.bag_process.terminate()
            try:
                self.bag_process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                self.get_logger().warn(
                    'bag record 프로세스가 5초 안에 종료되지 않아 강제 종료(kill)합니다.'
                )
                self.bag_process.kill()
                try:
                    self.bag_process.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    self.get_logger().error('bag record 프로세스 강제 종료도 실패했습니다 (좀비 프로세스 가능).')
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

    def call_arm(self, value: bool) -> bool:
        """arm/disarm 서비스를 호출하고 실제 성공 여부를 반환한다.

        기존 코드는 future.result()를 확인하지 않아서 arm이
        "Need Position Estimate" 등으로 거부돼도 노드가 그걸 모르고
        다음 단계로 진행하는 버그가 있었다.
        """
        if not self.arm_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('/mavros/cmd/arming 서비스를 찾을 수 없습니다.')
            return False

        req = CommandBool.Request()
        req.value = value
        future = self.arm_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

        result = future.result()
        if result is None:
            self.get_logger().error(f'arm({value}) 호출 타임아웃/실패 (응답 없음)')
            return False
        if not result.success:
            self.get_logger().error(f'arm({value}) 거부됨 (result={result.result})')
            return False
        return True

    def arm_with_retry(self) -> bool:
        """EKF가 아직 GPS 기반 위치추정을 확정하지 못한 상태에서는
        arm이 "Need Position Estimate"로 거부되는 경우가 흔하므로,
        일정 간격으로 재시도한다.
        """
        for attempt in range(1, self.arm_retry_count + 1):
            if self.call_arm(True):
                return True
            self.get_logger().warn(
                f'arm 재시도 {attempt}/{self.arm_retry_count} (EKF 준비 대기 중일 수 있음)'
            )
            time.sleep(self.arm_retry_interval)
        return False

    def call_set_mode(self, mode: str) -> bool:
        if not self.mode_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('/mavros/set_mode 서비스를 찾을 수 없습니다.')
            return False

        req = SetMode.Request()
        req.custom_mode = mode
        future = self.mode_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

        result = future.result()
        if result is None:
            self.get_logger().error(f'set_mode({mode}) 호출 타임아웃/실패 (응답 없음)')
            return False
        if not result.mode_sent:
            self.get_logger().error(f'set_mode({mode}) 거부됨')
            return False
        return True

    def call_takeoff(self, altitude: float) -> bool:
        if not self.takeoff_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('/mavros/cmd/takeoff 서비스를 찾을 수 없습니다.')
            return False

        # lat/lon을 0.0으로 보내면 ArduCopter가 이를 "실제 위도/경도 0,0 지점으로
        # 이동하라"는 유효 좌표로 해석해서 현재 위치와 너무 동떨어졌다는 이유로
        # NAV_TAKEOFF를 거부한다 (MAV_RESULT_FAILED, result=4로 실제 확인됨).
        # MAVProxy의 `takeoff` 명령은 내부적으로 lat/lon을 채우지 않고 보내는데,
        # 이는 "현재 위치 기준으로 수직 이륙"을 의미하는 NaN과 동일하게 처리된다.
        req = CommandTOL.Request()
        req.altitude = altitude
        req.latitude = float('nan')
        req.longitude = float('nan')
        req.min_pitch = 0.0
        req.yaw = float('nan')
        future = self.takeoff_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)

        result = future.result()
        if result is None:
            self.get_logger().error('takeoff 호출 타임아웃/실패 (응답 없음)')
            return False
        if not result.success:
            self.get_logger().error(f'takeoff 거부됨 (result={result.result})')
            return False
        return True

    def wait_for_takeoff_altitude(self, target_altitude: float) -> bool:
        """/mavros/local_position/pose 고도가 목표치 근처에 도달할 때까지 폴링.

        rclpy.spin_until_future_complete 없이 콜백이 계속 처리되도록
        spin_once를 짧게 반복 호출한다.
        """
        deadline = time.time() + self.takeoff_timeout
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=self.takeoff_poll_interval)
            if self.current_altitude is not None:
                if abs(self.current_altitude - target_altitude) <= self.takeoff_reach_threshold:
                    return True
        return False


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