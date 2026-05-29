#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import numpy as np
import subprocess

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy


def load_opencv_yaml(path):
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    data = {}
    for name in ['M1', 'D1', 'M2', 'D2', 'R1', 'R2', 'P1', 'P2', 'R', 'T']:
        node = fs.getNode(name)
        if node.empty():
            continue
        data[name] = node.mat()
    fs.release()
    return data


class StereoCameraPublisher(Node):
    def __init__(self):
        super().__init__('stereo_camera_publisher')

        self.declare_parameter('camera_device', '/dev/video41')
        self.declare_parameter('intrinsics_path',
            '/home/elf/binocular_camera_solution/save_img/20260524-115409/intrinsics.yml')
        self.declare_parameter('extrinsics_path',
            '/home/elf/binocular_camera_solution/save_img/20260524-115409/extrinsics.yml')
        self.declare_parameter('frame_id', 'camera_link')
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('exposure_auto', True)
        self.declare_parameter('exposure_absolute', 400)

        camera_device = self.get_parameter('camera_device').value
        intrinsics_path = self.get_parameter('intrinsics_path').value
        extrinsics_path = self.get_parameter('extrinsics_path').value
        self.frame_id = self.get_parameter('frame_id').value
        fps = self.get_parameter('fps').value
        exposure_auto = self.get_parameter('exposure_auto').value
        exposure_absolute = self.get_parameter('exposure_absolute').value

        self.get_logger().info(f'Loading intrinsics from {intrinsics_path}')
        intrinsics = load_opencv_yaml(intrinsics_path)
        self.get_logger().info(f'Loading extrinsics from {extrinsics_path}')
        extrinsics = load_opencv_yaml(extrinsics_path)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.left_rect_pub = self.create_publisher(
            Image, '/stereo_camera/left/image_rect', qos)
        self.right_rect_pub = self.create_publisher(
            Image, '/stereo_camera/right/image_rect', qos)
        self.left_info_pub = self.create_publisher(
            CameraInfo, '/stereo_camera/left/camera_info', qos)
        self.right_info_pub = self.create_publisher(
            CameraInfo, '/stereo_camera/right/camera_info', qos)

        self.bridge = CvBridge()

        M1 = intrinsics['M1']
        D1 = intrinsics['D1']
        M2 = intrinsics['M2']
        D2 = intrinsics['D2']
        R1 = extrinsics['R1']
        R2 = extrinsics['R2']
        P1 = extrinsics['P1'].copy()
        P2 = extrinsics['P2'].copy()
        P2[0, 3] /= 1000.0

        K1 = np.array([
            [P1[0,0], 0, P1[0,2]],
            [0, P1[1,1], P1[1,2]],
            [0, 0, 1]
        ], dtype=np.float64)
        K2 = np.array([
            [P2[0,0], 0, P2[0,2]],
            [0, P2[1,1], P2[1,2]],
            [0, 0, 1]
        ], dtype=np.float64)

        R1_np = R1.astype(np.float64)
        R2_np = R2.astype(np.float64)

        D1_np = D1.flatten()[:5].astype(np.float64)
        D2_np = D2.flatten()[:5].astype(np.float64)

        self.get_logger().info('Computing rectification maps...')
        img_size = (640, 480)
        R1_cv = R1_np.astype(np.float32)
        R2_cv = R2_np.astype(np.float32)

        map1_l, map2_l = cv2.initUndistortRectifyMap(
            M1, D1_np, R1_cv, K1, img_size, cv2.CV_16SC2)
        map1_r, map2_r = cv2.initUndistortRectifyMap(
            M2, D2_np, R2_cv, K2, img_size, cv2.CV_16SC2)
        self.get_logger().info('Rectification maps ready.')

        self._map1_l = map1_l
        self._map2_l = map2_l
        self._map1_r = map1_r
        self._map2_r = map2_r

        self.left_info_msg = self._build_camera_info(K1, D1_np, R1_np, P1)
        self.right_info_msg = self._build_camera_info(K2, D2_np, R2_np, P2)

        self.get_logger().info(f'Opening camera {camera_device}')
        self._setup_camera(camera_device, exposure_auto, exposure_absolute)

        self.cap = cv2.VideoCapture(camera_device, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        for _ in range(10):
            self.cap.read()

        self._pub_count = 0
        period = 1.0 / fps
        self.timer = self.create_timer(period, self.publish_images)
        self.get_logger().info(f'Stereo camera publisher started at {fps} FPS')

    def _setup_camera(self, device, auto, absolute):
        def set_ctrl(name, value):
            cmd = f'v4l2-ctl -d {device} --set-ctrl={name}={value}'
            subprocess.run(cmd, shell=True, stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL)
        if auto:
            set_ctrl('exposure_auto', 3)
        else:
            set_ctrl('exposure_auto', 1)
            set_ctrl('exposure_absolute', absolute)

    def _build_camera_info(self, K, D, R, P):
        msg = CameraInfo()
        msg.header.frame_id = self.frame_id
        msg.height = 480
        msg.width = 640
        msg.distortion_model = 'plumb_bob'

        msg.k = K.flatten().tolist()
        msg.r = R.flatten().tolist()

        P_flat = P.flatten()
        msg.p = [float(P_flat[i]) for i in range(12)]

        msg.d = [float(D[i]) for i in range(len(D))]

        return msg

    def publish_images(self):
        ret, frame = self.cap.read()
        if not ret or frame is None:
            self.get_logger().warn('Failed to read frame', throttle_duration_sec=1.0)
            return

        self._pub_count += 1
        if self._pub_count <= 10:
            return

        left_raw = frame[:, :640]
        right_raw = frame[:, 640:]

        left_rect = cv2.remap(left_raw, self._map1_l, self._map2_l, cv2.INTER_LINEAR)
        right_rect = cv2.remap(right_raw, self._map1_r, self._map2_r, cv2.INTER_LINEAR)

        stamp = self.get_clock().now().to_msg()

        left_msg = self.bridge.cv2_to_imgmsg(left_rect, encoding='bgr8')
        left_msg.header.stamp = stamp
        left_msg.header.frame_id = self.frame_id

        right_msg = self.bridge.cv2_to_imgmsg(right_rect, encoding='bgr8')
        right_msg.header.stamp = stamp
        right_msg.header.frame_id = self.frame_id

        self.left_info_msg.header.stamp = stamp
        self.right_info_msg.header.stamp = stamp

        self.left_rect_pub.publish(left_msg)
        self.right_rect_pub.publish(right_msg)
        self.left_info_pub.publish(self.left_info_msg)
        self.right_info_pub.publish(self.right_info_msg)

    def destroy_node(self):
        if hasattr(self, 'cap'):
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = StereoCameraPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()