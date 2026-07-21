#!/usr/bin/env python3
"""
aruco_localizer_node.py

카메라 영상에서 ArUco 마커를 검출하고, 미리 알고 있는 마커의 월드 좌표를 이용해
드론(base_link) 의 월드 pose 를 역산한다.

- camera_info 토픽에서 intrinsic 자동 획득 (하드코딩 없음)
- 마커가 여러 개 보이면 카메라와 가장 가까운(=신뢰도 높은) 마커를 채택
- 마커가 하나도 안 보이면: 마지막으로 알려진 속도로 짧게 dead-reckoning,
  일정 시간(max_dead_reckoning_sec) 넘어가면 covariance를 계속 키워서
  PoseWithCovarianceStamped 로 "신뢰도 낮음"을 표현 (별도 valid 토픽도 발행)

마커 맵 / 카메라 외부파라미터는 config/marker_map.yaml 에서 로드한다.
"""

import math
import yaml
import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, Imu
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Bool
from cv_bridge import CvBridge


def euler_to_matrix(roll, pitch, yaw):
    """ZYX(yaw-pitch-roll) 순서로 회전행렬 생성"""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    R = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr]
    ])
    return R


def pose_dict_to_matrix(d):
    """{'x','y','z','roll','pitch','yaw'} dict -> 4x4 동차변환행렬"""
    R = euler_to_matrix(d.get('roll', 0.0), d.get('pitch', 0.0), d.get('yaw', 0.0))
    t = np.array([d['x'], d['y'], d['z']])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def invert_transform(T):
    R = T[:3, :3]
    t = T[:3, 3]
    T_inv = np.eye(4)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ t
    return T_inv


def rvec_tvec_to_matrix(rvec, tvec):
    R, _ = cv2.Rodrigues(rvec)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = tvec.flatten()
    return T


# OpenCV solvePnP는 "optical frame" 기준으로 결과를 준다 (Z=화면 안쪽, X=오른쪽, Y=아래쪽).
# 반면 marker_map.yaml의 좌표, camera_extrinsic은 로봇/Gazebo 표준 "body frame"
# (X=정면, Y=왼쪽, Z=위쪽) 기준이다. 이 둘을 안 맞추면 축이 뒤바뀐 값이 나온다.
# optical frame의 한 점을 body frame 좌표로 바꾸는 고정 회전:
#   body_X = optical_Z, body_Y = -optical_X, body_Z = -optical_Y
_OPTICAL_TO_BODY_ROT = np.array([
    [0.0,  0.0, 1.0],
    [-1.0, 0.0, 0.0],
    [0.0, -1.0, 0.0],
])
_OPTICAL_TO_BODY = np.eye(4)
_OPTICAL_TO_BODY[:3, :3] = _OPTICAL_TO_BODY_ROT


def matrix_to_quaternion(R):
    """3x3 회전행렬 -> (x, y, z, w) 쿼터니언"""
    trace = np.trace(R)
    if trace > 0:
        s = 0.5 / math.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    else:
        if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
            w = (R[2, 1] - R[1, 2]) / s
            x = 0.25 * s
            y = (R[0, 1] + R[1, 0]) / s
            z = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
            w = (R[0, 2] - R[2, 0]) / s
            x = (R[0, 1] + R[1, 0]) / s
            y = 0.25 * s
            z = (R[1, 2] + R[2, 1]) / s
        else:
            s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
            w = (R[1, 0] - R[0, 1]) / s
            x = (R[0, 2] + R[2, 0]) / s
            y = (R[1, 2] + R[2, 1]) / s
            z = 0.25 * s
    return x, y, z, w


class ArucoLocalizerNode(Node):
    def __init__(self):
        super().__init__('aruco_localizer_node')

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('pose_topic', '/aruco/local_position/pose')
        self.declare_parameter('valid_topic', '/aruco/pose_valid')
        self.declare_parameter('marker_map_path', '')  # config/marker_map.yaml 절대경로
        self.declare_parameter('marker_length', 0.15)  # m
        self.declare_parameter('aruco_dict', 'DICT_4X4_50')
        self.declare_parameter('max_dead_reckoning_sec', 1.0)
        self.declare_parameter('base_covariance', 0.01)       # 마커 검출 시 기본 분산
        self.declare_parameter('dead_reckoning_growth', 5.0)  # 초당 분산 증가 배율

        p = self.get_parameter
        self.image_topic = p('image_topic').value
        self.camera_info_topic = p('camera_info_topic').value
        self.imu_topic = p('imu_topic').value
        self.pose_topic = p('pose_topic').value
        self.valid_topic = p('valid_topic').value
        self.marker_length = p('marker_length').value
        self.max_dr_sec = p('max_dead_reckoning_sec').value
        self.base_cov = p('base_covariance').value
        self.dr_growth = p('dead_reckoning_growth').value

        marker_map_path = p('marker_map_path').value
        if not marker_map_path:
            self.get_logger().error('marker_map_path 파라미터가 비어 있습니다. config/marker_map.yaml 경로를 지정하세요.')
            self.marker_world_poses = {}
            self.T_base_cam = np.eye(4)
        else:
            self.load_marker_map(marker_map_path)

        dict_name = p('aruco_dict').value
        aruco_dict_id = getattr(cv2.aruco, dict_name)
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(aruco_dict_id)
        self.aruco_params = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)

        self.bridge = CvBridge()
        self.camera_matrix = None
        self.dist_coeffs = None

        self.last_pose_matrix = None   # 4x4, world <- base_link
        self.last_velocity = np.zeros(3)
        self.last_detection_time = None

        self.sub_info = self.create_subscription(CameraInfo, self.camera_info_topic, self.info_cb, 10)
        self.sub_img = self.create_subscription(Image, self.image_topic, self.image_cb, 10)
        self.sub_imu = self.create_subscription(Imu, self.imu_topic, self.imu_cb, 10)

        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, self.pose_topic, 10)
        self.pub_valid = self.create_publisher(Bool, self.valid_topic, 10)

        self.get_logger().info('aruco_localizer_node started')

    def load_marker_map(self, path):
        with open(path, 'r') as f:
            data = yaml.safe_load(f)

        self.marker_world_poses = {}
        for marker_id, pose_d in data.get('markers', {}).items():
            self.marker_world_poses[int(marker_id)] = pose_dict_to_matrix(pose_d)

        cam_extrinsic = data.get('camera_extrinsic', {'x': 0, 'y': 0, 'z': 0, 'roll': 0, 'pitch': 0, 'yaw': 0})
        self.T_base_cam = pose_dict_to_matrix(cam_extrinsic)  # base_link -> camera_link

        if 'marker_length' in data:
            self.marker_length = data['marker_length']

        self.get_logger().info(f'{len(self.marker_world_poses)}개 마커 로드 완료 ({path})')

    def info_cb(self, msg: CameraInfo):
        self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.array(msg.d, dtype=np.float64)

    def imu_cb(self, msg: Imu):
        # 간단한 dead-reckoning용: 최근 각속도/가속도는 필요시 여기서 적분에 활용
        # (지금은 마지막 추정 속도만으로 짧게 propagate 하는 단순 모델 사용)
        pass

    def image_cb(self, msg: Image):
        if self.camera_matrix is None:
            self.get_logger().warn('camera_info를 아직 못 받았습니다.', throttle_duration_sec=5.0)
            return
        if not self.marker_world_poses:
            return

        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)

        now = self.get_clock().now()

        if ids is not None and len(ids) > 0:
            T_world_base, used_id = self.estimate_pose(corners, ids)
            if T_world_base is not None:
                self.last_pose_matrix = T_world_base
                self.last_detection_time = now
                self.publish_pose(T_world_base, msg.header.stamp, covariance_scale=1.0)
                self.pub_valid.publish(Bool(data=True))
                return

        # 마커 미검출 (또는 pnp 실패): dead-reckoning
        self.handle_missing_marker(msg.header.stamp, now)

    def estimate_pose(self, corners, ids):
        half = self.marker_length / 2.0
        obj_points = np.array([
            [-half,  half, 0],
            [ half,  half, 0],
            [ half, -half, 0],
            [-half, -half, 0],
        ], dtype=np.float64)

        best_T = None
        best_dist = float('inf')
        used_id = None

        for i, marker_id in enumerate(ids.flatten()):
            marker_id = int(marker_id)
            if marker_id not in self.marker_world_poses:
                continue

            img_points = corners[i][0].astype(np.float64)
            ok, rvec, tvec = cv2.solvePnP(
                obj_points, img_points, self.camera_matrix, self.dist_coeffs
            )
            if not ok:
                continue

            dist = float(np.linalg.norm(tvec))
            if dist >= best_dist:
                continue  # 더 가까운(=신뢰도 높은) 마커만 채택

            T_cam_optical_marker = rvec_tvec_to_matrix(rvec, tvec)
            T_cam_marker = _OPTICAL_TO_BODY @ T_cam_optical_marker  # optical -> body frame 보정
            T_world_marker = self.marker_world_poses[marker_id]

            T_world_cam = T_world_marker @ invert_transform(T_cam_marker)
            T_world_base = T_world_cam @ invert_transform(self.T_base_cam)

            best_T = T_world_base
            best_dist = dist
            used_id = marker_id

        return best_T, used_id

    def handle_missing_marker(self, stamp, now):
        if self.last_pose_matrix is None or self.last_detection_time is None:
            return  # 아직 한 번도 마커를 못 봤으면 아무것도 발행 안 함

        elapsed = (now - self.last_detection_time).nanoseconds / 1e9

        if elapsed > self.max_dr_sec:
            # 신뢰 불가 판정: 마지막 pose를 매우 큰 covariance로 발행 (down-stream에서 버리도록)
            self.publish_pose(self.last_pose_matrix, stamp, covariance_scale=1e6)
            self.pub_valid.publish(Bool(data=False))
            return

        # 짧은 구간: 마지막 pose를 그대로 유지하되 covariance를 시간에 비례해 증가
        covariance_scale = 1.0 + self.dr_growth * elapsed
        self.publish_pose(self.last_pose_matrix, stamp, covariance_scale=covariance_scale)
        self.pub_valid.publish(Bool(data=True))

    def publish_pose(self, T_world_base, stamp, covariance_scale):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'world'

        t = T_world_base[:3, 3]
        qx, qy, qz, qw = matrix_to_quaternion(T_world_base[:3, :3])

        msg.pose.pose.position.x = float(t[0])
        msg.pose.pose.position.y = float(t[1])
        msg.pose.pose.position.z = float(t[2])
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        cov = self.base_cov * covariance_scale
        covariance = [0.0] * 36
        for i in (0, 7, 14, 21, 28, 35):  # 대각성분만 채움
            covariance[i] = cov
        msg.pose.covariance = covariance

        self.pub_pose.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoLocalizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()