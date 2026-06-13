import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range


class PlannerNode(Node):
    """
    Applies obstacle suppression to drive intent and outputs final /cmd_vel.

    If the ultrasonic sensor reads closer than obstacle_cm, forward motion
    is zeroed and a short backup command is issued instead. Turning is
    always allowed so Sparki can recover.

    Also converts the normalised Twist from intent_node into the integer
    motor speeds the bridge expects via /cmd_vel (bridge converts internally).
    """

    def __init__(self):
        super().__init__('planner_node')
        self.declare_parameter('obstacle_cm', 15.0)
        self.declare_parameter('backup_speed', -0.2)   # m/s, negative = back
        self.declare_parameter('cmd_vel_rate', 10.0)   # Hz output rate

        self._obstacle_cm   = self.get_parameter('obstacle_cm').value
        self._backup_speed  = self.get_parameter('backup_speed').value
        rate                = self.get_parameter('cmd_vel_rate').value

        self._range_m     = 999.0   # last ultrasonic reading
        self._intent      = Twist() # last intent from intent_node

        self._pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_subscription(Twist,  '/intent/drive',      self._on_intent, 1)
        self.create_subscription(Range,  '/sparki/ultrasonic', self._on_range,  1)

        self.create_timer(1.0 / rate, self._publish)

    def _on_range(self, msg):
        self._range_m = msg.range

    def _on_intent(self, msg):
        self._intent = msg

    def _publish(self):
        out = Twist()
        obstacle = self._range_m < (self._obstacle_cm / 100.0)

        if obstacle and self._intent.linear.x > 0:
            # Blocked — back up, no turn
            out.linear.x  = self._backup_speed
            out.angular.z = 0.0
        else:
            out.linear.x  = self._intent.linear.x
            out.angular.z = self._intent.angular.z

        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
