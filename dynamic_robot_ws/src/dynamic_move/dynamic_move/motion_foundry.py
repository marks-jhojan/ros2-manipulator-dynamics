import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from dynamic_move.ur5e_four_dof_model import UR5eFourDOFModel


class MotionFoundry(Node):
    """
    Nodo de dinámica directa para el UR5e reducido a 4 GDL.

    Recibe torques articulares, calcula aceleraciones mediante
    el modelo dinámico e integra posiciones y velocidades.
    """

    def __init__(self):
        super().__init__('motion_foundry')

        self.model = UR5eFourDOFModel()
        self.number_of_joints = 4

        self.joint_names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_1_joint',
        ]

        self.torque_subscription = self.create_subscription(
            Float64MultiArray,
            '/joint_torques',
            self.torque_callback,
            10
        )

        self.state_publisher = self.create_publisher(
            JointState,
            '/joint_states',
            10
        )

        self.acceleration_publisher = self.create_publisher(
            Float64MultiArray,
            '/joint_accelerations',
            10
        )

        self.sample_time = 0.02

        self.timer = self.create_timer(
            self.sample_time,
            self.simulation_step
        )

        # Se usa la posición inicial de la referencia de orbit_weaver.
        self.position = np.array(
            [-0.40, -0.87, 0.62, -0.43],
            dtype=float
        )

        self.velocity = np.zeros(
            self.number_of_joints,
            dtype=float
        )

        self.acceleration = np.zeros(
            self.number_of_joints,
            dtype=float
        )

        self.applied_torque = np.zeros(
            self.number_of_joints,
            dtype=float
        )

        # Límites numéricos y físicos simplificados.
        self.maximum_velocity = np.array(
            [2.0, 2.0, 2.5, 3.0],
            dtype=float
        )

        self.maximum_acceleration = np.array(
            [8.0, 8.0, 10.0, 5.0],
            dtype=float
        )

        self.torque_received = False

        self.start_time = self.get_clock().now()
        self.last_log_time = 0.0

        self.get_logger().info(
            'Motion Foundry iniciado: publicando el estado dinámico en /joint_states.'
        )

    def torque_callback(self, message):
        """Recibe los cuatro torques articulares."""

        if len(message.data) != self.number_of_joints:
            self.get_logger().warning(
                'El mensaje /joint_torques debe contener exactamente 4 valores.'
            )
            return

        self.applied_torque = np.asarray(
            message.data,
            dtype=float
        )

        self.torque_received = True

    def simulation_step(self):
        """
        Resuelve la dinámica directa y aplica integración
        semiimplícita de Euler.
        """

        if self.torque_received:
            try:
                calculated_acceleration = self.model.forward_dynamics(
                    self.position,
                    self.velocity,
                    self.applied_torque
                )

                self.acceleration = np.clip(
                    calculated_acceleration,
                    -self.maximum_acceleration,
                    self.maximum_acceleration
                )

                # Euler semiimplícito:
                # primero se actualiza velocidad y luego posición.
                self.velocity = (
                    self.velocity
                    + self.acceleration * self.sample_time
                )

                self.velocity = np.clip(
                    self.velocity,
                    -self.maximum_velocity,
                    self.maximum_velocity
                )

                self.position = (
                    self.position
                    + self.velocity * self.sample_time
                )

                self.position = self.model.wrap_angles(
                    self.position
                )

            except np.linalg.LinAlgError:
                self.get_logger().error(
                    'No se pudo resolver la matriz de inercia.'
                )

                self.acceleration = np.zeros(
                    self.number_of_joints,
                    dtype=float
                )

        self.publish_state()

    def publish_state(self):
        """Publica posiciones, velocidades, aceleraciones y torques."""

        state_message = JointState()

        state_message.header.stamp = (
            self.get_clock().now().to_msg()
        )

        state_message.name = self.joint_names
        state_message.position = self.position.tolist()
        state_message.velocity = self.velocity.tolist()
        state_message.effort = self.applied_torque.tolist()

        self.state_publisher.publish(
            state_message
        )

        acceleration_message = Float64MultiArray()
        acceleration_message.data = self.acceleration.tolist()

        self.acceleration_publisher.publish(
            acceleration_message
        )

        current_time = self.get_clock().now()

        elapsed_time = (
            current_time - self.start_time
        ).nanoseconds * 1.0e-9

        if elapsed_time - self.last_log_time >= 2.0:
            self.last_log_time = elapsed_time

            position_degrees = np.rad2deg(
                self.position
            )

            self.get_logger().info(
                'Estado [deg]: {:.2f}, {:.2f}, {:.2f}, {:.2f} | '
                'Velocidad [rad/s]: {:.3f}, {:.3f}, {:.3f}, {:.3f}'.format(
                    position_degrees[0],
                    position_degrees[1],
                    position_degrees[2],
                    position_degrees[3],
                    self.velocity[0],
                    self.velocity[1],
                    self.velocity[2],
                    self.velocity[3]
                )
            )


def main(args=None):
    rclpy.init(args=args)

    node = MotionFoundry()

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
