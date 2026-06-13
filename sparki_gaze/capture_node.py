import time
import threading
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

_IMAGE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class CaptureNode(Node):
    def __init__(self):
        super().__init__('capture_node')
        self.declare_parameter('camera_device', '/dev/video0')
        self.declare_parameter('full_width', 2560)
        self.declare_parameter('full_height', 1440)
        self.declare_parameter('fps', 30)
        self.declare_parameter('iris_fps', 8)

        device   = self.get_parameter('camera_device').value
        w        = self.get_parameter('full_width').value
        h        = self.get_parameter('full_height').value
        fps      = self.get_parameter('fps').value
        iris_fps = self.get_parameter('iris_fps').value

        self._iris_interval = 1.0 / iris_fps
        self._last_iris_pub = 0.0
        self._running = True

        self._bridge = CvBridge()
        self._pub_full    = self.create_publisher(Image, '/camera/full',    _IMAGE_QOS)
        self._pub_preview = self.create_publisher(Image, '/camera/preview', _IMAGE_QOS)
        self._pub_iris    = self.create_publisher(Image, '/camera/iris',    _IMAGE_QOS)

        self._cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        # MJPG must be set before resolution — only MJPG supports 2K on this camera
        self._cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self._cap.set(cv2.CAP_PROP_FPS, fps)

        if not self._cap.isOpened():
            self.get_logger().error(f'Cannot open camera device {device}')
            raise RuntimeError('Camera open failed')

        ok, frame = self._cap.read()
        if not ok:
            self.get_logger().error(f'First frame read failed on {device}')
            raise RuntimeError('Camera first read failed')
        actual_h, actual_w = frame.shape[:2]
        self.get_logger().info(f'Camera {device} opened at {actual_w}x{actual_h}')

        # Run capture loop in a background thread so cap.read() blocking never
        # stalls the ROS executor. The thread publishes directly via thread-safe publishers.
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()

    def _capture_loop(self):
        while self._running and rclpy.ok():
            ok, frame = self._cap.read()
            if not ok:
                self.get_logger().warning('Frame read failed')
                continue

            now = self.get_clock().now().to_msg()

            # Only publish full/preview when someone is subscribed — encoding
            # large frames unconditionally would halve the effective capture rate.
            if self._pub_full.get_subscription_count() > 0:
                full_msg = self._bridge.cv2_to_imgmsg(frame, encoding='bgr8')
                full_msg.header.stamp = now
                full_msg.header.frame_id = 'camera'
                self._pub_full.publish(full_msg)

            if self._pub_preview.get_subscription_count() > 0:
                preview = cv2.resize(frame, (1920, 1080))
                prev_msg = self._bridge.cv2_to_imgmsg(preview, encoding='bgr8')
                prev_msg.header.stamp = now
                prev_msg.header.frame_id = 'camera'
                self._pub_preview.publish(prev_msg)

            t = time.monotonic()
            if t - self._last_iris_pub >= self._iris_interval:
                self._last_iris_pub = t
                iris_small = cv2.resize(frame, (640, 360))
                iris_msg = self._bridge.cv2_to_imgmsg(iris_small, encoding='bgr8')
                iris_msg.header.stamp = now
                iris_msg.header.frame_id = 'camera'
                self._pub_iris.publish(iris_msg)

    def destroy_node(self):
        self._running = False
        self._cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CaptureNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
