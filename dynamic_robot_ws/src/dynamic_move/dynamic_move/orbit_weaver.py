import numpy as np

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray


class OrbitWeaver(Node):
    """
    Genera una referencia articular suave para las primeras
    cuatro articulaciones del modelo reducido del UR5e.
    """

    def __init__(self):
        super().__init__('orbit_weaver')

        self.reference_publisher = self.create_publisher(
            Float64MultiArray,
            '/joint_reference',
            10
        )

        # Periodo de publicación: 0.02 s = 50 Hz.
        self.sample_time = 0.02

        self.timer = self.create_timer(
            self.sample_time,
            self.publish_reference
        )

        self.start_time = self.get_clock().now()

        # Posición central de cada articulación en radianes.
        self.center = np.array(
            [0.0, -0.65, 0.90, -0.25],
            dtype=float
        )

        # Amplitudes articulares en radianes.
        self.amplitude = np.array(
            [0.40, 0.22, 0.28, 0.18],
            dtype=float
        )

        # Frecuencias angulares de cada articulación en rad/s.
        self.frequency = np.array(
            [0.35, 0.30, 0.40, 0.50],
            dtype=float
        )

        self.last_log_second = -1

        self.get_logger().info(
            'Orbit Weaver iniciado: publicando referencias en /joint_reference'
        )

    def publish_reference(self):
        """
        Calcula una referencia armónica suave:

        qd(t)   = qc - A*cos(w*t)
        dqd(t)  = A*w*sin(w*t)
        ddqd(t) = A*w^2*cos(w*t)
        """

        current_time = self.get_clock().now()

        elapsed_time = (
            current_time - self.start_time
        ).nanoseconds * 1.0e-9

        desired_position = (
            self.center
            - self.amplitude
            * np.cos(self.frequency * elapsed_time)
        )

        desired_velocity = (
            self.amplitude
            * self.frequency
            * np.sin(self.frequency * elapsed_time)
        )

        desired_acceleration = (
            self.amplitude
            * np.square(self.frequency)
            * np.cos(self.frequency * elapsed_time)
        )

        message = Float64MultiArray()

        message.data = np.concatenate(
            (
                desired_position,
                desired_velocity,
                desired_acceleration
            )
        ).tolist()

        self.reference_publisher.publish(message)

        current_second = int(elapsed_time)

        if (
            current_second % 5 == 0
            and current_second != self.last_log_second
        ):
            self.last_log_second = current_second

            position_degrees = np.rad2deg(
                desired_position
            )

            self.get_logger().info(
                't={:.1f} s | Referencia [deg]: '
                '{:.2f}, {:.2f}, {:.2f}, {:.2f}'.format(
                    elapsed_time,
                    position_degrees[0],
                    position_degrees[1],
                    position_degrees[2],
                    position_degrees[3]
                )
            )


def main(args=None):
    rclpy.init(args=args)

    node = OrbitWeaver()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
