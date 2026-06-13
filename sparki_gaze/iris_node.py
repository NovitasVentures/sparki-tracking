import os
import cv2
import mediapipe as mp
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from geometry_msgs.msg import Vector3
from std_msgs.msg import Float32
from cv_bridge import CvBridge

# Nose tip — always visible, unaffected by glasses, tracks head turn well
_NOSE_TIP = 1

_DEFAULT_MODEL = os.path.join(
    os.path.dirname(__file__), '..', '..', '..', '..', 'share',
    'sparki_gaze', 'models', 'face_landmarker.task'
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

        model_path = os.path.realpath(
            self.get_parameter('model_path').value
        )

        opts = mp.tasks.vision.FaceLandmarkerOptions(
            base_options=mp.tasks.BaseOptions(model_asset_path=model_path),
            running_mode=mp.tasks.vision.RunningMode.IMAGE,
            num_faces=1,
            min_face_detection_confidence=0.5,
            min_tracking_confidence=0.5,
            output_face_blendshapes=False,
            output_facial_transformation_matrixes=False,
        )
        self._landmarker = mp.tasks.vision.FaceLandmarker.create_from_options(opts)

        self._bridge = CvBridge()
        self._pub_iris = self.create_publisher(Vector3, '/gaze/iris', 10)
        self._pub_conf = self.create_publisher(Float32, '/gaze/confidence', 10)
        self.create_subscription(Image, '/camera/iris', self._on_frame, _IMAGE_QOS)

    def _on_frame(self, msg):
        frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        mp_img = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        result = self._landmarker.detect(mp_img)

        conf_msg = Float32()
        if not result.face_landmarks:
            conf_msg.data = 0.0
            self._pub_conf.publish(conf_msg)
            return

        nose = result.face_landmarks[0][_NOSE_TIP]

        conf_msg.data = 1.0
        self._pub_conf.publish(conf_msg)

        gaze_msg = Vector3()
        gaze_msg.x = float(nose.x)  # normalized [0, 1], 0.5 = center
        gaze_msg.y = float(nose.y)
        gaze_msg.z = 0.0
        self._pub_iris.publish(gaze_msg)

    def destroy_node(self):
        self._landmarker.close()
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
