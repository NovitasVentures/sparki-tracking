import os
import cv2
import mediapipe as mp
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Vector3
from std_msgs.msg import Float32
from cv_bridge import CvBridge

# Right iris center landmark index in the 478-landmark FaceLandmarker set
_RIGHT_IRIS_CENTER = 473

_DEFAULT_MODEL = os.path.join(
    os.path.dirname(__file__), '..', '..', '..', '..', 'share',
    'sparki_gaze', 'models', 'face_landmarker.task'
)


class IrisNode(Node):
    def __init__(self):
        super().__init__('iris_node')
        self.declare_parameter('min_confidence', 0.6)
        self.declare_parameter('model_path', _DEFAULT_MODEL)

        self._min_conf = self.get_parameter('min_confidence').value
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
        self._pub_iris = self.create_publisher(Vector3, '/gaze/iris', 1)
        self._pub_conf = self.create_publisher(Float32, '/gaze/confidence', 1)
        self.create_subscription(Image, '/camera/full', self._on_frame, 1)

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

        landmarks = result.face_landmarks[0]
        iris = landmarks[_RIGHT_IRIS_CENTER]

        presence = getattr(iris, 'presence', None)
        confidence = float(presence) if presence is not None else 1.0
        conf_msg.data = confidence
        self._pub_conf.publish(conf_msg)

        if confidence < self._min_conf:
            return

        iris_msg = Vector3()
        iris_msg.x = float(iris.x)  # normalized [0, 1]
        iris_msg.y = float(iris.y)
        iris_msg.z = 0.0
        self._pub_iris.publish(iris_msg)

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
