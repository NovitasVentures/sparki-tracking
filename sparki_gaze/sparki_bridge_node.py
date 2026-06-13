import serial
import threading
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Int16
from sensor_msgs.msg import Range


class SparkiBridgeNode(Node):
    def __init__(self):
        super().__init__('sparki_bridge_node')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)

        self._port_name = self.get_parameter('port').value
        self._baud = self.get_parameter('baud').value
        self._serial = None
        self._lock = threading.Lock()

        self._pub_us = self.create_publisher(Range, '/sparki/ultrasonic', 1)
        self.create_subscription(Int16,  '/sparki/head_cmd', self._on_head_cmd, 1)
        self.create_subscription(Twist,  '/cmd_vel',         self._on_cmd_vel,  1)

        self._connect()

        # Sensor uplink reader runs in background thread
        self._reader_thread = threading.Thread(target=self._read_loop, daemon=True)
        self._reader_thread.start()

    def _connect(self):
        try:
            self._serial = serial.Serial(self._port_name, self._baud, timeout=1.0)
            self.get_logger().info(f'Connected to Sparki on {self._port_name}')
        except serial.SerialException as e:
            self.get_logger().warning(f'Serial connect failed ({e}); running without hardware')
            self._serial = None

    def _send(self, cmd: str):
        with self._lock:
            if self._serial is None or not self._serial.is_open:
                return
            try:
                self._serial.write((cmd + '\n').encode())
            except serial.SerialException as e:
                self.get_logger().warning(f'Serial write error: {e}; reconnecting')
                self._serial = None
                self._connect()

    def _on_head_cmd(self, msg):
        angle = max(-90, min(90, int(msg.data)))
        self._send(f'H{angle}')

    def _on_cmd_vel(self, msg):
        # Convert Twist to differential motor speeds [-100, 100].
        # linear.x in [-1, 1] m/s maps to base speed;
        # angular.z in [-1, 1] rad/s adds differential.
        linear  = max(-1.0, min(1.0, msg.linear.x))
        angular = max(-1.0, min(1.0, msg.angular.z))

        # Scale to [-100, 100] with angular mixing
        # angular.z positive = turn left → left wheel slower, right faster
        left  = int((linear - angular) * 100)
        right = int((linear + angular) * 100)
        left  = max(-100, min(100, left))
        right = max(-100, min(100, right))

        self._send(f'M{left},{right}')

    def _read_loop(self):
        while rclpy.ok():
            with self._lock:
                ser = self._serial
            if ser is None or not ser.is_open:
                import time; time.sleep(1.0)
                continue
            try:
                raw = ser.readline().decode('ascii', errors='ignore').strip()
            except serial.SerialException:
                continue

            if raw.startswith('US'):
                try:
                    cm = float(raw[2:])
                    msg = Range()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = 'sparki'
                    msg.radiation_type = Range.ULTRASOUND
                    msg.field_of_view = 0.26   # ~15 degrees
                    msg.min_range = 0.02
                    msg.max_range = 3.0
                    msg.range = cm / 100.0
                    self._pub_us.publish(msg)
                except ValueError:
                    pass

    def destroy_node(self):
        if self._serial and self._serial.is_open:
            self._serial.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SparkiBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
