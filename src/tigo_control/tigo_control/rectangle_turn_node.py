import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


def normalize_angle(angle: float) -> float:
    """Normaliza ângulo para o intervalo [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class RectangleTurnNode(Node):
    """Nó em malha fechada (via /odom) para percorrer um retângulo girando 90°."""

    def __init__(self):
        super().__init__('rectangle_turn_node')

        self.declare_parameter('linear_speed', 0.25)
        self.declare_parameter('angular_speed', 1.0)
        self.declare_parameter('forward_dist', 0.65)
        self.declare_parameter('side_dist', 0.87)
        self.declare_parameter('turn_angle_deg', 90.0)
        self.declare_parameter('pause_sec', 0.5)
        self.declare_parameter('kp_yaw', 1.5)

        self.linear_speed = abs(
            self.get_parameter('linear_speed').get_parameter_value().double_value
        )
        self.angular_speed = abs(
            self.get_parameter('angular_speed').get_parameter_value().double_value
        )
        self.forward_dist = abs(
            self.get_parameter('forward_dist').get_parameter_value().double_value
        )
        self.side_dist = abs(
            self.get_parameter('side_dist').get_parameter_value().double_value
        )
        self.turn_angle_deg = abs(
            self.get_parameter('turn_angle_deg').get_parameter_value().double_value
        )
        self.pause_sec = abs(
            self.get_parameter('pause_sec').get_parameter_value().double_value
        )
        self.kp_yaw = self.get_parameter('kp_yaw').get_parameter_value().double_value

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self._odom_callback, 10)

        self.has_odom = False
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

    def _odom_callback(self, msg: Odometry) -> None:
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        self.has_odom = True

    def _wait_for_odom(self, timeout_sec: float = 5.0) -> bool:
        deadline = time.time() + timeout_sec
        while not self.has_odom and time.time() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.has_odom

    def _publish_twist(self, vx: float, wz: float) -> None:
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.pub.publish(msg)

    def stop(self, duration: float = 0.5) -> None:
        end_time = time.time() + duration
        while time.time() < end_time and rclpy.ok():
            self._publish_twist(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)

    def move_forward(self, target_dist: float) -> None:
        x0, y0, yaw0 = self.x, self.y, self.yaw
        timeout = max(5.0, (target_dist / max(0.05, self.linear_speed)) * 3.0)
        deadline = time.time() + timeout

        while rclpy.ok() and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            traveled = math.hypot(self.x - x0, self.y - y0)
            remaining = target_dist - traveled
            if remaining <= 0.01:
                break

            vx = max(0.12, min(self.linear_speed, remaining * 1.5))
            yaw_err = normalize_angle(yaw0 - self.yaw)
            wz = max(-0.4, min(0.4, self.kp_yaw * yaw_err))
            self._publish_twist(vx, wz)
            time.sleep(0.03)

        self.get_logger().info(
            f'Trecho concluido: alvo={target_dist:.2f}m, odom={math.hypot(self.x - x0, self.y - y0):.2f}m'
        )

    def turn_right(self, angle_deg: float) -> None:
        target_rad = math.radians(angle_deg)
        prev_yaw = self.yaw
        turned = 0.0
        timeout = max(4.0, (target_rad / max(0.2, self.angular_speed)) * 3.0)
        deadline = time.time() + timeout

        while rclpy.ok() and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            turned += normalize_angle(prev_yaw - self.yaw)
            prev_yaw = self.yaw

            remaining = target_rad - turned
            if remaining <= math.radians(1.5):
                break

            wz = -max(0.35, min(self.angular_speed, remaining * 2.0))
            self._publish_twist(0.0, wz)
            time.sleep(0.03)

        self.get_logger().info(
            f'Giro concluido: alvo={angle_deg:.1f} deg, odom={math.degrees(turned):.1f} deg'
        )

    def run_rectangle(self) -> None:
        if self.linear_speed <= 0.0 or self.angular_speed <= 0.0:
            self.get_logger().error('linear_speed e angular_speed devem ser maiores que zero.')
            return

        if not self._wait_for_odom():
            self.get_logger().error(
                'Nao recebi mensagens em /odom! Verifique se o arduino_bridge esta rodando.'
            )
            return

        self.get_logger().info(
            f'Iniciando retangulo em malha fechada (/odom): '
            f'{self.forward_dist:.2f}m x {self.side_dist:.2f}m'
        )

        for i, dist in enumerate(
            [self.forward_dist, self.side_dist, self.forward_dist, self.side_dist], start=1
        ):
            if not rclpy.ok():
                break
            self.get_logger().info(f'Lado {i}: andando {dist:.2f} m')
            self.move_forward(dist)
            self.stop(self.pause_sec)

            if not rclpy.ok():
                break
            self.get_logger().info(f'Canto {i}: girando {self.turn_angle_deg:.1f} graus a direita')
            self.turn_right(self.turn_angle_deg)
            self.stop(self.pause_sec)

        self.get_logger().info('Trajeto concluido.')


def main(args=None):
    rclpy.init(args=args)
    node = RectangleTurnNode()
    try:
        node.run_rectangle()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop(0.5)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
