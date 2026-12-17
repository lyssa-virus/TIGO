import math
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node


class RectangleTurnNode(Node):
    """Nó que comanda o TIGO para percorrer um retângulo andando para frente e girando 90°."""

    def __init__(self):
        super().__init__('rectangle_turn_node')

        self.declare_parameter('linear_speed', 0.25)
        self.declare_parameter('angular_speed', 1.0)
        self.declare_parameter('forward_dist', 0.65)
        self.declare_parameter('side_dist', 0.87)
        self.declare_parameter('turn_angle_deg', 90.0)
        self.declare_parameter('pause_sec', 0.5)
        self.declare_parameter('rate_hz', 10.0)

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
        self.rate_hz = max(
            3.0, self.get_parameter('rate_hz').get_parameter_value().double_value
        )

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def _publish_for(self, vx: float, wz: float, duration: float) -> None:
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        period = 1.0 / self.rate_hz
        end_time = time.time() + duration
        while time.time() < end_time and rclpy.ok():
            self.pub.publish(msg)
            time.sleep(period)

    def stop(self, duration: float = 0.5) -> None:
        self._publish_for(0.0, 0.0, duration)

    def run_rectangle(self) -> None:
        if self.linear_speed <= 0.0 or self.angular_speed <= 0.0:
            self.get_logger().error('linear_speed e angular_speed devem ser maiores que zero.')
            return

        t_forward = self.forward_dist / self.linear_speed
        t_side = self.side_dist / self.linear_speed
        t_turn = math.radians(self.turn_angle_deg) / self.angular_speed

        # Aguarda descoberta do assinante (/arduino_bridge) antes de iniciar
        time.sleep(1.0)

        self.get_logger().info(
            f'Iniciando retangulo com giros: {self.forward_dist:.2f}m x {self.side_dist:.2f}m'
        )

        sides = [
            ('lado 1 (65cm)', t_forward),
            ('lado 2 (87cm)', t_side),
            ('lado 3 (65cm)', t_forward),
            ('lado 4 (87cm)', t_side),
        ]

        for label, t_move in sides:
            if not rclpy.ok():
                break
            self.get_logger().info(f'Andando para frente - {label} por {t_move:.2f}s')
            self._publish_for(self.linear_speed, 0.0, t_move)
            self.stop(self.pause_sec)

            if not rclpy.ok():
                break
            self.get_logger().info(
                f'Girando {self.turn_angle_deg:.1f} graus para a direita por {t_turn:.2f}s'
            )
            self._publish_for(0.0, -self.angular_speed, t_turn)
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
