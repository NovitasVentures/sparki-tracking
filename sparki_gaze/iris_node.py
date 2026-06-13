import os
import threading
import cv2
import mediapipe as mp
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from geometry_msgs.msg import Vector3
from std_msgs.msg import Float32
from cv_bridge import CvBridge

_DEFAULT_MODEL = os.path.join(
    os.path.dirname(__file__), '..', '..', '..', '..', 'share',
    'sparki_gaze', 'models', 'face_detector.tflite'
)

_IMAGE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class IrisNode(Node):
    def __init__(self):
        super().__init__('iris_node')
        self.declare_parameter('model_path', _DEFAULT_MODEL)

        model_path = os.path.realpath(self.get_parameter('model_path').value)

        opts = mp.tasks.vision.FaceDetectorOptions(
            base_options=mp.tasks.BaseOptions(model_asset_path=model_path),
            running_mode=mp.tasks.vision.RunningMode.IMAGE,
            min_detection_confidence=0.5,
        )
        self._detector = mp.tasks.vision.FaceDetector.create_from_options(opts)

        self._bridge = CvBridge()
        self._pub_iris = self.create_publisher(Vector3, '/gaze/iris', 10)
        self._pub_conf = self.create_publisher(Float32, '/gaze/confidence', 10)

        self._frame_lock  = threading.Lock()
        self._pending     = None
        self._frame_event = threading.Event()

        self._worker = threading.Thread(target=self._detection_loop, daemon=True)
        self._worker.start()

        self.create_subscription(Image, '/camera/iris', self._on_frame, _IMAGE_QOS)

    def _on_frame(self, msg):
        frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        with self._frame_lock:
            self._pending = rgb
        self._frame_event.set()

    def _detection_loop(self):
        while rclpy.ok():
            self._frame_event.wait()
            self._frame_event.clear()

            with self._frame_lock:
                rgb = self._pending
                self._pending = None

            if rgb is None:
                continue

            h, w = rgb.shape[:2]
            mp_img = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            result = self._detector.detect(mp_img)

            conf_msg = Float32()
            if not result.detections:
                conf_msg.data = 0.0
                self._pub_conf.publish(conf_msg)
                continue

            # Use the highest-confidence detection
            det = max(result.detections, key=lambda d: d.categories[0].score)
            score = det.categories[0].score
            bb = det.bounding_box

            # Normalize box center to [0,1] in image coordinates
            cx = (bb.origin_x + bb.width  / 2.0) / w
            cy = (bb.origin_y + bb.height / 2.0) / h

            conf_msg.data = float(score)
            self._pub_conf.publish(conf_msg)

            gaze_msg = Vector3()
            gaze_msg.x = float(cx)
            gaze_msg.y = float(cy)
            self._pub_iris.publish(gaze_msg)

    def destroy_node(self):
        self._frame_event.set()
        self._detector.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = IrisNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
