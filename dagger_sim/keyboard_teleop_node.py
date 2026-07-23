#!/usr/bin/env python3
"""
keyboard_teleop_node.py

USB 조종기 대신 키보드로 조종하기 위한 노드. joystick_bridge_node와 완전히
동일한 두 토픽 인터페이스로 발행하므로, sim_teleop_node / episode_manager_node
등 하위 노드는 전혀 수정할 필요가 없다. launch 파일에서 joystick_bridge_node
대신 이 노드를 켜기만 하면 된다.

발행:
  1) rc_in_topic  (기본 /joystick/rc_in, mavros_msgs/RCIn)
     -> sim_teleop_node가 구독 (학습 라벨 계산용)
  2) override_topic (기본 /mavros/rc/override, mavros_msgs/OverrideRCIn)
     -> ArduPilot 쪽 안전로직(land-detector 등)이 실제 스틱 입력으로 인식하게 함

키 매핑 (누르고 있는 동안 최대값 PWM, 떼면 중립 1500으로 복귀):
  W / S : Pitch 전진 / 후진   (ch2, index1, vx)
  A / D : Roll  좌 / 우       (ch1, index0, vy)
  Q / E : Yaw   좌 / 우       (ch4, index3, yaw_rate)
  R / F : Throttle 상승/하강  (ch3, index2, vz)
  SPACE : 모든 축 즉시 중립 (비상 정지용)

주의: pynput은 OS 레벨(X11)에서 키 입력을 후킹하기 때문에, 터미널에
포커스가 없어도 동작한다 (curses 기반과 달리 ros2 launch로 여러 노드를
한 화면에 띄워도 정상 작동). 대신 X11 세션이 필요하다 - 순정 Wayland
세션에서는 전역 후킹이 막힐 수 있으니, 그 경우 XWayland로 뜨는
터미널에서 실행하거나 X11 세션으로 로그인해서 사용할 것.

설치:
  pip install pynput --break-system-packages
"""

import threading

import rclpy
from rclpy.node import Node
from mavros_msgs.msg import RCIn, OverrideRCIn

try:
    from pynput import keyboard
except ImportError:
    keyboard = None


PWM_MIN = 1000
PWM_MAX = 2000
PWM_NEUTRAL = 1500

# 문자 키 -> (채널 인덱스, 방향) 매핑. 방향: +1 또는 -1
KEY_MAP = {
    'w': (1, +1),  # pitch -> ch2(index1), vx+
    's': (1, -1),
    'a': (0, -1),  # roll  -> ch1(index0), vy-
    'd': (0, +1),
    'q': (3, -1),  # yaw   -> ch4(index3)
    'e': (3, +1),
    'r': (2, +1),  # throttle -> ch3(index2)
    'f': (2, -1),
}


class KeyboardTeleopNode(Node):
    def __init__(self):
        super().__init__('keyboard_teleop_node')

        if keyboard is None:
            self.get_logger().error(
                "pynput이 설치되어 있지 않습니다. "
                "'pip install pynput --break-system-packages' 로 설치 후 다시 실행하세요."
            )
            raise RuntimeError('pynput not installed')

        self.declare_parameter('rc_in_topic', '/joystick/rc_in')
        self.declare_parameter('override_topic', '/mavros/rc/override')
        self.declare_parameter('rate_hz', 20.0)

        rc_in_topic = self.get_parameter('rc_in_topic').value
        override_topic = self.get_parameter('override_topic').value
        rate_hz = self.get_parameter('rate_hz').value

        self.pub_rc_in = self.create_publisher(RCIn, rc_in_topic, 10)
        self.pub_override = self.create_publisher(OverrideRCIn, override_topic, 10)

        # 현재 눌려있는 매핑 대상 키 집합. press/release 이벤트로 갱신되며
        # 락으로 보호해서 리스너 스레드와 타이머 콜백 스레드 간 경쟁을 막는다.
        self._lock = threading.Lock()
        self._pressed = set()

        self.listener = keyboard.Listener(on_press=self._on_press, on_release=self._on_release)
        self.listener.start()

        self.timer = self.create_timer(1.0 / rate_hz, self.timer_cb)

        self.get_logger().info(
            f'keyboard_teleop_node started: rc_in={rc_in_topic}, override={override_topic}, '
            f'rate={rate_hz}Hz. W/S=전진후진 A/D=좌우 Q/E=요 R/F=상승하강 SPACE=긴급정지'
        )

    def _key_char(self, key):
        try:
            return key.char.lower()
        except AttributeError:
            return None

    def _on_press(self, key):
        if key == keyboard.Key.space:
            with self._lock:
                self._pressed.clear()
            return
        ch = self._key_char(key)
        if ch in KEY_MAP:
            with self._lock:
                self._pressed.add(ch)

    def _on_release(self, key):
        ch = self._key_char(key)
        if ch in KEY_MAP:
            with self._lock:
                self._pressed.discard(ch)

    def timer_cb(self):
        channels = [PWM_NEUTRAL] * 8

        with self._lock:
            pressed = set(self._pressed)

        # 채널별 순 방향 계산. 반대 방향 키가 동시에 눌리면 서로 상쇄되어
        # 중립으로 처리된다 (예: A+D 동시입력 -> roll 중립).
        net = {0: 0, 1: 0, 2: 0, 3: 0}
        for ch in pressed:
            idx, direction = KEY_MAP[ch]
            net[idx] += direction

        for idx, val in net.items():
            if val > 0:
                channels[idx] = PWM_MAX
            elif val < 0:
                channels[idx] = PWM_MIN
            else:
                channels[idx] = PWM_NEUTRAL

        stamp = self.get_clock().now().to_msg()

        # 1) sim_teleop_node용
        rc_in_msg = RCIn()
        rc_in_msg.header.stamp = stamp
        rc_in_msg.rssi = 255
        rc_in_msg.channels = channels
        self.pub_rc_in.publish(rc_in_msg)

        # 2) ArduPilot용 override (mavros_msgs/OverrideRCIn.channels는 길이 18 고정,
        #    65535 = "이 채널은 override 안 함")
        override_msg = OverrideRCIn()
        override_channels = [65535] * 18
        override_channels[0:4] = channels[0:4]
        override_msg.channels = override_channels
        self.pub_override.publish(override_msg)


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.listener.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()