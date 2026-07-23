#!/usr/bin/env python3
"""
sim_teleop_node.py

RC 입력(mavros_msgs/RCIn, PWM 1000~2000)을 받아서
1) GUIDED 모드 속도 setpoint로 mavros에 전달 (PositionTarget, BODY_NED)
2) 학습 라벨용 (vx, vy, vz, yaw_rate)을 별도 토픽으로 발행 (TwistStamped)

채널 매핑 (고정):
  ch1 = Roll     -> vy
  ch2 = Pitch    -> vx
  ch3 = Throttle -> vz   (중립 PWM이 1500이 아니라 1493일 수 있음, 파라미터로 처리)
  ch4 = Yaw      -> yaw_rate

20Hz 주기 실행, 데드존 적용, 0.5초 워치독(신호 끊기면 즉시 정지 명령).

게이팅(/teleop/enabled):
  episode_manager_node가 이륙(takeoff) 시퀀스를 진행하는 동안에는
  이 노드가 계속 setpoint(특히 vz=0 hover 명령)를 20Hz로 쏘고 있으면
  ArduCopter GUIDED 모드가 가장 최근 setpoint를 우선시하기 때문에
  NAV_TAKEOFF 상승 목표가 그 즉시 덮어써져서 이륙이 무산되는 문제가 있었다.
  이를 막기 위해 /teleop/enabled (std_msgs/Bool) 토픽을 구독해서
  False인 동안에는 setpoint/label 발행 자체를 완전히 건너뛴다.
  기본값은 True (독립적으로 이 노드만 테스트할 때는 그대로 동작).
"""

import rclpy
from rclpy.node import Node
from mavros_msgs.msg import RCIn, PositionTarget
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool


class SimTeleopNode(Node):
    def __init__(self):
        super().__init__('sim_teleop_node')

        # ---- 파라미터 (launch에서 오버라이드 가능) ----
        self.declare_parameter('rc_topic', '/mavros/rc/in')
        self.declare_parameter('setpoint_topic', '/mavros/setpoint_raw/local')
        self.declare_parameter('label_topic', '/teleop/cmd_vel_label')
        self.declare_parameter('enable_topic', '/teleop/enabled')

        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('deadzone_pwm', 30)
        self.declare_parameter('watchdog_timeout_sec', 0.5)

        # 노드 시작 시 기본 활성화 여부.
        # episode_manager_node와 함께 쓸 때는 launch에서 False로 넘기고,
        # episode_manager가 이륙 완료 후 True로 전환하는 걸 권장.
        self.declare_parameter('enabled_default', True)

        # PWM 채널 인덱스 (0-based, mavros RCIn.channels 배열 기준)
        self.declare_parameter('ch_roll', 0)
        self.declare_parameter('ch_pitch', 1)
        self.declare_parameter('ch_throttle', 2)
        self.declare_parameter('ch_yaw', 3)

        # 중립값 (throttle만 1493처럼 어긋날 수 있음)
        self.declare_parameter('neutral_roll', 1500)
        self.declare_parameter('neutral_pitch', 1500)
        self.declare_parameter('neutral_throttle', 1493)
        self.declare_parameter('neutral_yaw', 1500)

        # PWM 편차 -> 실제 속도(m/s, rad/s) 변환 스케일
        self.declare_parameter('pwm_range', 500.0)      # 중립 기준 최대 편차 (보통 500)
        self.declare_parameter('max_vxy', 1.5)          # m/s
        self.declare_parameter('max_vz', 1.0)           # m/s
        self.declare_parameter('max_yaw_rate', 1.0)      # rad/s

        p = self.get_parameter
        self.rc_topic = p('rc_topic').value
        self.setpoint_topic = p('setpoint_topic').value
        self.label_topic = p('label_topic').value
        self.enable_topic = p('enable_topic').value
        self.rate_hz = p('rate_hz').value
        self.deadzone = p('deadzone_pwm').value
        self.watchdog_timeout = p('watchdog_timeout_sec').value

        self.ch_roll = p('ch_roll').value
        self.ch_pitch = p('ch_pitch').value
        self.ch_throttle = p('ch_throttle').value
        self.ch_yaw = p('ch_yaw').value

        self.neutral = {
            'roll': p('neutral_roll').value,
            'pitch': p('neutral_pitch').value,
            'throttle': p('neutral_throttle').value,
            'yaw': p('neutral_yaw').value,
        }

        self.pwm_range = p('pwm_range').value
        self.max_vxy = p('max_vxy').value
        self.max_vz = p('max_vz').value
        self.max_yaw_rate = p('max_yaw_rate').value

        self.enabled = bool(p('enabled_default').value)

        # ---- pub/sub ----
        self.sub_rc = self.create_subscription(RCIn, self.rc_topic, self.rc_cb, 10)
        self.sub_enable = self.create_subscription(Bool, self.enable_topic, self.enable_cb, 10)
        self.pub_setpoint = self.create_publisher(PositionTarget, self.setpoint_topic, 10)
        self.pub_label = self.create_publisher(TwistStamped, self.label_topic, 10)

        self.last_channels = None
        self.last_rc_time = self.get_clock().now()

        timer_period = 1.0 / self.rate_hz
        self.timer = self.create_timer(timer_period, self.timer_cb)

        self.get_logger().info(
            f'sim_teleop_node started: rc={self.rc_topic} -> setpoint={self.setpoint_topic}, '
            f'label={self.label_topic}, rate={self.rate_hz}Hz, enable_topic={self.enable_topic}, '
            f'enabled_default={self.enabled}'
        )

    def enable_cb(self, msg: Bool):
        if msg.data != self.enabled:
            self.get_logger().info(f'teleop {"활성화" if msg.data else "비활성화"} (/{self.enable_topic})')
        self.enabled = msg.data

    def rc_cb(self, msg: RCIn):
        self.last_channels = list(msg.channels)
        self.last_rc_time = self.get_clock().now()

    def apply_deadzone(self, pwm_val, neutral):
        diff = pwm_val - neutral
        if abs(diff) < self.deadzone:
            return 0.0
        # 데드존 넘은 만큼만 유효 편차로 사용 (연속성 유지 위해 데드존만큼 빼줌)
        sign = 1.0 if diff > 0 else -1.0
        return sign * (abs(diff) - self.deadzone)

    def scale(self, diff, max_val):
        effective_range = self.pwm_range - self.deadzone
        if effective_range <= 0:
            return 0.0
        ratio = diff / effective_range
        ratio = max(-1.0, min(1.0, ratio))
        return ratio * max_val

    def timer_cb(self):
        if not self.enabled:
            # 게이팅 비활성 상태: setpoint를 아예 발행하지 않는다.
            # (episode_manager_node가 이륙 시퀀스를 진행 중일 수 있으므로
            #  여기서 vz=0 같은 값을 보내면 NAV_TAKEOFF와 경합해 이륙이 무산될 수 있음)
            return

        now = self.get_clock().now()
        elapsed = (now - self.last_rc_time).nanoseconds / 1e9

        if self.last_channels is None or elapsed > self.watchdog_timeout:
            # 워치독: 신호 없음 -> 안전 정지(hover) 명령
            self.publish_cmd(0.0, 0.0, 0.0, 0.0, now)
            return

        ch = self.last_channels
        try:
            roll_pwm = ch[self.ch_roll]
            pitch_pwm = ch[self.ch_pitch]
            throttle_pwm = ch[self.ch_throttle]
            yaw_pwm = ch[self.ch_yaw]
        except IndexError:
            self.get_logger().warn('RCIn.channels 배열 길이가 예상보다 짧습니다.', throttle_duration_sec=5.0)
            self.publish_cmd(0.0, 0.0, 0.0, 0.0, now)
            return

        d_roll = self.apply_deadzone(roll_pwm, self.neutral['roll'])
        d_pitch = self.apply_deadzone(pitch_pwm, self.neutral['pitch'])
        d_throttle = self.apply_deadzone(throttle_pwm, self.neutral['throttle'])
        d_yaw = self.apply_deadzone(yaw_pwm, self.neutral['yaw'])

        vy = self.scale(d_roll, self.max_vxy)        # Roll -> vy
        vx = self.scale(d_pitch, self.max_vxy)        # Pitch -> vx
        vz = self.scale(d_throttle, self.max_vz)      # Throttle -> vz
        yaw_rate = self.scale(d_yaw, self.max_yaw_rate)  # Yaw -> yaw_rate

        self.publish_cmd(vx, vy, vz, yaw_rate, now)

    def publish_cmd(self, vx, vy, vz, yaw_rate, stamp):
        # 1) mavros GUIDED 속도 setpoint (BODY_NED 기준)
        sp = PositionTarget()
        sp.header.stamp = stamp.to_msg()
        sp.header.frame_id = 'base_link'
        sp.coordinate_frame = PositionTarget.FRAME_BODY_NED
        sp.type_mask = (
            PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ |
            PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ |
            PositionTarget.IGNORE_YAW
        )
        sp.velocity.x = vx
        sp.velocity.y = vy
        sp.velocity.z = vz
        sp.yaw_rate = yaw_rate
        self.pub_setpoint.publish(sp)

        # 2) 학습 라벨 (실제로 명령한 값 그대로, bag에 기록됨)
        label = TwistStamped()
        label.header.stamp = stamp.to_msg()
        label.header.frame_id = 'base_link'
        label.twist.linear.x = vx
        label.twist.linear.y = vy
        label.twist.linear.z = vz
        label.twist.angular.z = yaw_rate
        self.pub_label.publish(label)


def main(args=None):
    rclpy.init(args=args)
    node = SimTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()