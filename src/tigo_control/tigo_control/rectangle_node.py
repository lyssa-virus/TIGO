import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node


class RectangleNode(Node):
    """Nó que comanda o TIGO para percorrer um retângulo em malha aberta."""

    def __init__(self):
        super().__init__('rectangle_node')

        self.declare_parameter('speed', 0.25)
        self.declare_parameter('forward_dist', 0.65)
        self.declare_parameter('right_dist', 0.87)
        self.declare_parameter('pause_sec', 0.5)
        self.declare_parameter('rate_hz', 10.0)

        self.speed = abs(self.get_parameter('speed').get_parameter_value().double_value)
        self.forward_dist = abs(
            self.get_parameter('forward_dist').get_parameter_value().double_value
        )
        self.right_dist = abs(
            self.get_parameter('right_dist').get_parameter_value().double_value
        )
        self.pause_sec = abs(
            self.get_parameter('pause_sec').get_parameter_value().double_value
        )
        self.rate_hz = max(
            3.0, self.get_parameter('rate_hz').get_parameter_value().double_value
        )

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def _publish_for(self, vx: float, vy: float, duration: float) -> None:
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        period = 1.0 / self.rate_hz
        end_time = time.time() + duration
        while time.time() < end_time and rclpy.ok():
            self.pub.publish(msg)
            time.sleep(period)

    def stop(self, duration: float = 0.5) -> None:
        self._publish_for(0.0, 0.0, duration)

    def run_rectangle(self) -> None:
        if self.speed <= 0.0:
            self.get_logger().error('Parametro speed deve ser maior que zero.')
            return

        t_forward = self.forward_dist / self.speed
        t_right = self.right_dist / self.speed

        # Aguarda descoberta do assinante (/arduino_bridge) antes de iniciar
        time.sleep(1.0)

        segments = [
            ('frente', self.speed, 0.0, t_forward),
            ('direita', 0.0, -self.speed, t_right),
            ('tras', -self.speed, 0.0, t_forward),
            ('esquerda', 0.0, self.speed, t_right),
        ]

        self.get_logger().info(
            f'Iniciando trajeto: {self.forward_dist:.2f}m x {self.right_dist:.2f}m '
            f'a {self.speed:.2f} m/s'
        )
        for label, vx, vy, duration in segments:
            if not rclpy.ok():
                break
            self.get_logger().info(
                f'Movendo {label}: vx={vx:.2f}, vy={vy:.2f} por {duration:.2f}s'
            )
            self._publish_for(vx, vy, duration)
            self.stop(self.pause_sec)

        self.get_logger().info('Trajeto concluido.')


def main(args=None):
    rclpy.init(args=args)
    node = RectangleNode()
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
