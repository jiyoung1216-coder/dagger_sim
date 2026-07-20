#!/usr/bin/env python3
"""
goal_vector_node.py

현재 pose와 에피소드 목표 pose를 비교해 "목표까지의 상대 벡터"를 계산한다.
모델 입력으로 쓸 값은 바디 프레임(base_link) 기준 상대 벡터다.
  - 월드 프레임 그대로 쓰면 드론이 회전할 때마다 같은 상황도 다른 숫자로 보여서
    학습이 불필요하게 어려워짐 -> yaw로 회전시켜 바디 프레임으로 변환.

pose_topic 은 실기체에서는 /mavros/local_position/pose (PoseStamped),
시뮬레이션에서는 /aruco/local_position/pose (PoseWithCovarianceStamped) 를 쓰므로
파라미터로 메시지 타입을 선택할 수 있게 했다. (나중에 이식할 때 launch remap만 바꾸면 됨)

발행:
  /goal/relative_vector_body  (geometry_msgs/Vector3Stamped) - 학습 입력으로 쓸 값
  /goal/relative_vector_world (geometry_msgs/Vector3Stamped) - 디버그/로깅용
  /goal/distance_bearing      (std_msgs/Float32MultiArray)   - [거리(m), 방위각오차(rad)]
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Vector3Stamped
from std_msgs.msg import Float32MultiArray


def quaternion_to_yaw(q):
    # ZYX 오일러의 yaw만 추출
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class GoalVectorNode(Node):
    def __init__(self):
        super().__init__('goal_vector_node')

        self.declare_parameter('pose_topic', '/aruco/local_position/pose')
        self.declare_parameter('pose_msg_type', 'pose_with_covariance')  # 'pose_stamped' | 'pose_with_covariance'
        self.declare_parameter('goal_topic', '/episode/goal_pose')
        self.declare_parameter('body_vector_topic', '/goal/relative_vector_body')
        self.declare_parameter('world_vector_topic', '/goal/relative_vector_world')
        self.declare_parameter('distance_bearing_topic', '/goal/distance_bearing')

        p = self.get_parameter
        self.pose_msg_type = p('pose_msg_type').value
        goal_topic = p('goal_topic').value
        body_topic = p('body_vector_topic').value
        world_topic = p('world_vector_topic').value
        db_topic = p('distance_bearing_topic').value
        pose_topic = p('pose_topic').value

        if self.pose_msg_type == 'pose_stamped':
            self.sub_pose = self.create_subscription(PoseStamped, pose_topic, self.pose_stamped_cb, 10)
        elif self.pose_msg_type == 'pose_with_covariance':
            self.sub_pose = self.create_subscription(
                PoseWithCovarianceStamped, pose_topic, self.pose_cov_cb, 10)
        else:
            raise ValueError(f"알 수 없는 pose_msg_type: {self.pose_msg_type}")

        self.sub_goal = self.create_subscription(PoseStamped, goal_topic, self.goal_cb, 10)

        self.pub_body = self.create_publisher(Vector3Stamped, body_topic, 10)
        self.pub_world = self.create_publisher(Vector3Stamped, world_topic, 10)
        self.pub_db = self.create_publisher(Float32MultiArray, db_topic, 10)

        self.goal = None  # (x, y, z) world

        self.get_logger().info(f'goal_vector_node started (pose_topic={pose_topic}, type={self.pose_msg_type})')

    def goal_cb(self, msg: PoseStamped):
        self.goal = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)

    def pose_stamped_cb(self, msg: PoseStamped):
        self.process(msg.header.stamp, msg.pose.position, msg.pose.orientation)

    def pose_cov_cb(self, msg: PoseWithCovarianceStamped):
        self.process(msg.header.stamp, msg.pose.pose.position, msg.pose.pose.orientation)

    def process(self, stamp, position, orientation):
        if self.goal is None:
            return

        dx = self.goal[0] - position.x
        dy = self.goal[1] - position.y
        dz = self.goal[2] - position.z

        # 월드 프레임 벡터 발행 (디버그용)
        world_vec = Vector3Stamped()
        world_vec.header.stamp = stamp
        world_vec.header.frame_id = 'world'
        world_vec.vector.x, world_vec.vector.y, world_vec.vector.z = dx, dy, dz
        self.pub_world.publish(world_vec)

        # 바디 프레임으로 회전 (yaw만 고려, 드론은 롤/피치가 작다고 가정)
        yaw = quaternion_to_yaw(orientation)
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        bx = cos_y * dx + sin_y * dy
        by = -sin_y * dx + cos_y * dy
        bz = dz

        body_vec = Vector3Stamped()
        body_vec.header.stamp = stamp
        body_vec.header.frame_id = 'base_link'
        body_vec.vector.x, body_vec.vector.y, body_vec.vector.z = bx, by, bz
        self.pub_body.publish(body_vec)

        # 거리 / 방위각 오차 (수평면 기준)
        distance = math.sqrt(dx * dx + dy * dy + dz * dz)
        bearing_error = math.atan2(by, bx)  # 바디 프레임 기준, 0이면 정면이 목표 방향
        db = Float32MultiArray()
        db.data = [float(distance), float(bearing_error)]
        self.pub_db.publish(db)


def main(args=None):
    rclpy.init(args=args)
    node = GoalVectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()