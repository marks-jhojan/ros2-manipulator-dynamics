import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from dynamic_move.ur5e_four_dof_model import UR5eFourDOFModel


class TorqueForge(Node):
    """
    Nodo encargado de calcular la dinámica inversa del
    manipulador UR5e reducido a cuatro grados de libertad.
    """

    def __init__(self):
        super().__init__('torque_forge')

        self.model = UR5eFourDOFModel()
        self.number_of_joints = 4

        self.reference_subscription = self.create_subscription(
            Float64MultiArray,
            '/joint_reference',
            self.reference_callback,
            10
        )

        self.state_subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.state_callback,
            10
        )

        self.torque_publisher = self.create_publisher(
            Float64MultiArray,
            '/joint_torques',
            10
        )

        self.error_publisher = self.create_publisher(
            Float64MultiArray,
            '/tracking_error',
            10
        )

        # Periodo de cálculo: 0.02 segundos, equivalente a 50 Hz.
        self.sample_time = 0.02

        self.timer = self.create_timer(
            self.sample_time,
            self.calculate_torques
        )

        # Variables articulares deseadas.
        self.desired_position = np.zeros(
            self.number_of_joints,
            dtype=float
        )

        self.desired_velocity = np.zeros(
            self.number_of_joints,
            dtype=float
        )

        self.desired_acceleration = np.zeros(
            self.number_of_joints,
            dtype=float
        )

        # Estado articular medido o simulado.
        self.current_position = np.zeros(
            self.number_of_joints,
            dtype=float
        )

        self.current_velocity = np.zeros(
            self.number_of_joints,
            dtype=float
        )

        # Ganancias del controlador de torque computado.
        self.kp = np.array(
            [45.0, 55.0, 48.0, 8.0],
            dtype=float
        )

        self.kd = np.array(
            [13.0, 15.0, 12.0, 3.0],
            dtype=float
        )

        self.reference_received = False
        self.state_received = False

        self.last_log_time = 0.0
        self.start_time = self.get_clock().now()

        self.get_logger().info(
            'Torque Forge iniciado: esperando referencia y estado articular.'
        )

    def reference_callback(self, message):
        """
        Recibe un vector con doce elementos:

        0-3: posiciones deseadas.
        4-7: velocidades deseadas.
        8-11: aceleraciones deseadas.
        """

        if len(message.data) != 12:
            self.get_logger().warning(
                'La referencia debe contener exactamente 12 valores.'
            )
            return

        reference = np.asarray(
            message.data,
            dtype=float
        )

        self.desired_position = reference[0:4]
        self.desired_velocity = reference[4:8]
        self.desired_acceleration = reference[8:12]

        self.reference_received = True

    def state_callback(self, message):
        """Recibe las posiciones y velocidades articulares."""

        if len(message.position) < self.number_of_joints:
            self.get_logger().warning(
                'El mensaje /joint_states no contiene cuatro posiciones.'
            )
            return

        self.current_position = np.asarray(
            message.position[0:4],
            dtype=float
        )

        if len(message.velocity) >= self.number_of_joints:
            self.current_velocity = np.asarray(
                message.velocity[0:4],
                dtype=float
            )
        else:
            self.current_velocity = np.zeros(
                self.number_of_joints,
                dtype=float
            )

        self.state_received = True

    def calculate_torques(self):
        """Calcula y publica los torques articulares."""

        if not self.reference_received or not self.state_received:
            return

        position_error = (
            self.desired_position
            - self.current_position
        )

        velocity_error = (
            self.desired_velocity
            - self.current_velocity
        )

        commanded_acceleration = (
            self.desired_acceleration
            + self.kp * position_error
            + self.kd * velocity_error
        )

        torque = self.model.inverse_dynamics(
            self.current_position,
            self.current_velocity,
            commanded_acceleration
        )

        torque_message = Float64MultiArray()
        torque_message.data = torque.tolist()

        self.torque_publisher.publish(
            torque_message
        )

        error_message = Float64MultiArray()

        error_message.data = np.concatenate(
            (
                position_error,
                velocity_error
            )
        ).tolist()

        self.error_publisher.publish(
            error_message
        )

        current_time = self.get_clock().now()

        elapsed_time = (
            current_time - self.start_time
        ).nanoseconds * 1.0e-9

        if elapsed_time - self.last_log_time >= 2.0:
            self.last_log_time = elapsed_time

            position_error_degrees = np.rad2deg(
                position_error
            )

            self.get_logger().info(
                'Error [deg]: {:.3f}, {:.3f}, {:.3f}, {:.3f} | '
                'Torque [Nm]: {:.2f}, {:.2f}, {:.2f}, {:.2f}'.format(
                    position_error_degrees[0],
                    position_error_degrees[1],
                    position_error_degrees[2],
                    position_error_degrees[3],
                    torque[0],
                    torque[1],
                    torque[2],
                    torque[3]
                )
            )


def main(args=None):
    rclpy.init(args=args)

    node = TorqueForge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

