#!/usr/bin/env python3
"""
joystick_bridge_node.py

USB 조종기(게임패드로 인식된 것)를 pygame으로 읽어서 두 곳에 동시 발행한다:

  1. /mavros/rc/override (mavros_msgs/OverrideRCIn)
     -> ArduPilot 쪽에 "진짜 조종간 입력"으로 반영됨. 이게 있어야 ArduPilot의
        내부 상태(land-detector, ground-idle 자동 disarm 로직 등)가 실제
        스틱 움직임을 인식한다. 주의: 이 값은 mavros_msgs.RC_CHANNELS
        텔레메트리(/mavros/rc/in)에는 절대 다시 나타나지 않는다 (ArduPilot
        자체의 제약 - override는 제어에는 반영되지만 텔레메트리엔 안 보임).
        그래서 /mavros/rc/in echo로는 override가 되는지 확인할 수 없다.

  2. /joystick/rc_in (mavros_msgs/RCIn, sim_teleop_node 전용)
     -> 1번 이유 때문에 sim_teleop_node가 /mavros/rc/in을 봐서는 조종값을
        절대 못 받으므로, sim_teleop_node는 이 토픽을 rc_topic 파라미터로
        직접 구독하도록 launch에서 설정되어 있다.

즉 ArduPilot 쪽 안전로직(1번)과 우리 학습라벨 계산(2번)에 각각 필요한 값을
같은 조이스틱 입력으로부터 동시에 만들어서 보내는 구조.

설치:
  pip install pygame --break-system-packages   (또는 sudo apt install python3-pygame)

사용 전 확인:
  jstest /dev/input/js0 로 axis 번호와 스틱 매핑을 먼저 확인할 것.
  이 스크립트의 AXIS_MAP 기본값은 "축0=Roll, 축1=Pitch, 축2=Throttle, 축3=Yaw"
  가정인데, 실제 조종기에서 확인된 매핑과 일치하면 그대로 사용.
"""

import time

import pygame
import rclpy
from rclpy.node import Node
from mavros_msgs.msg import RCIn, OverrideRCIn

# jstest 결과 보고 실제 축 번호에 맞게 조정하세요.
# 값: (axis_index, invert)  invert=True면 방향 반대로
AXIS_MAP = {
    'roll':     (0, False),
    'pitch':    (1, False),
    'throttle': (2, False),
    'yaw':      (3, False),
}

AXIS_RANGE = 32767.0        # pygame 조이스틱 axis 값 범위 (-1.0~1.0로 정규화된 값 기준이면 다름, 아래 참고)
PWM_MIN = 1000
PWM_MAX = 2000
PWM_NEUTRAL = 1500


class JoystickBridgeNode(Node):
    def __init__(self):
        super().__init__('joystick_bridge_node')

        self.declare_parameter('rc_in_topic', '/joystick/rc_in')
        self.declare_parameter('override_topic', '/mavros/rc/override')
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('joystick_index', 0)

        rc_in_topic = self.get_parameter('rc_in_topic').value
        override_topic = self.get_parameter('override_topic').value
        rate_hz = self.get_parameter('rate_hz').value
        joystick_index = self.get_parameter('joystick_index').value

        pygame.init()
        pygame.joystick.init()

        if pygame.joystick.get_count() == 0:
            self.get_logger().error('조이스틱을 찾을 수 없습니다. USB 연결 및 jstest로 인식 여부를 먼저 확인하세요.')
            raise RuntimeError('No joystick found')

        self.joystick = pygame.joystick.Joystick(joystick_index)
        self.joystick.init()
        self.get_logger().info(f'조이스틱 연결됨: {self.joystick.get_name()} (axes={self.joystick.get_numaxes()})')

        self.pub_rc_in = self.create_publisher(RCIn, rc_in_topic, 10)
        self.pub_override = self.create_publisher(OverrideRCIn, override_topic, 10)

        self.timer = self.create_timer(1.0 / rate_hz, self.timer_cb)

    def axis_to_pwm(self, value, invert):
        # pygame은 보통 -1.0 ~ 1.0 범위로 정규화된 값을 준다 (get_axis 사용 시).
        if invert:
            value = -value
        value = max(-1.0, min(1.0, value))
        pwm = PWM_NEUTRAL + value * (PWM_MAX - PWM_MIN) / 2.0
        return int(pwm)

    def timer_cb(self):
        pygame.event.pump()  # pygame 이벤트 큐 갱신 (필수)

        channels = [PWM_NEUTRAL] * 8
        channels[2] = PWM_MIN  # throttle 기본은 최소값(안전) - 실제 값은 아래에서 덮어씀

        for name, (axis_idx, invert) in AXIS_MAP.items():
            if axis_idx >= self.joystick.get_numaxes():
                continue
            raw = self.joystick.get_axis(axis_idx)
            pwm = self.axis_to_pwm(raw, invert)

            if name == 'roll':
                channels[0] = pwm
            elif name == 'pitch':
                channels[1] = pwm
            elif name == 'throttle':
                channels[2] = pwm
            elif name == 'yaw':
                channels[3] = pwm

        stamp = self.get_clock().now().to_msg()

        # 1) sim_teleop_node용 (학습 라벨 계산)
        rc_in_msg = RCIn()
        rc_in_msg.header.stamp = stamp
        rc_in_msg.rssi = 255
        rc_in_msg.channels = channels
        self.pub_rc_in.publish(rc_in_msg)

        # 2) ArduPilot용 override (arm/land-detector가 실제 스틱을 인식하게 함)
        # mavros_msgs/OverrideRCIn.channels 는 길이 18 고정, NO_OVERRIDE(65535)면 "그 채널은 그대로 둠"
        override_msg = OverrideRCIn()
        override_channels = [65535] * 18  # 65535 = "이 채널은 override 안 함" (mavros_msgs 버전 무관하게 안전한 리터럴)
        override_channels[0:4] = channels[0:4]
        override_msg.channels = override_channels
        self.pub_override.publish(override_msg)


def main(args=None):
    rclpy.init(args=args)
    node = JoystickBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        pygame.quit()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()