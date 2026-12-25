import json

import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from dynamic.robot_model import (
    inverse_dynamics_control
)


class InverseDynamicsNode(Node):
    def __init__(self):
        super().__init__('inverse_dynamics_node')

        self.reference_subscription = (
            self.create_subscription(
                String,
                '/joint_reference',
                self.reference_callback,
                10
            )
        )

        self.state_subscription = (
            self.create_subscription(
                String,
                '/joint_states',
                self.state_callback,
                10
            )
        )

        self.torque_publisher = (
            self.create_publisher(
                String,
                '/joint_torques',
                10
            )
        )

        self.declare_parameter(
            'simulation_mode',
            'inverse'
        )
        self.declare_parameter(
            'gravity',
            9.81
        )
        self.declare_parameter(
            'masses',
            [2.0, 1.6, 1.2, 0.8]
        )
        self.declare_parameter(
            'lengths',
            [0.25, 0.30, 0.22, 0.18]
        )
        self.declare_parameter(
            'inertias',
            [0.060, 0.050, 0.030, 0.020]
        )
        self.declare_parameter(
            'damping',
            [0.12, 0.10, 0.08, 0.05]
        )
        self.declare_parameter(
            'kp',
            [18.0, 22.0, 16.0, 8.0]
        )
        self.declare_parameter(
            'kd',
            [5.0, 5.0, 3.5, 1.8]
        )
        self.declare_parameter(
            'maximum_torque',
            [20.0, 18.0, 12.0, 6.0]
        )

        self.actual_position = np.zeros(
            4,
            dtype=float
        )

        self.actual_velocity = np.zeros(
            4,
            dtype=float
        )

        self.have_state = False
        self.counter = 0

        self.get_logger().info(
            'Nodo de dinámica inversa iniciado.'
        )

    @staticmethod
    def _array(values):
        return np.asarray(values, dtype=float)

    def state_callback(self, msg):
        try:
            data = json.loads(msg.data)

            self.actual_position = self._array(
                data['position']
            )

            self.actual_velocity = self._array(
                data['velocity']
            )

            self.have_state = True

        except (
            json.JSONDecodeError,
            KeyError,
            TypeError,
            ValueError
        ) as error:
            self.get_logger().error(
                f'No se pudo leer /joint_states: '
                f'{error}'
            )

    def reference_callback(self, msg):
        mode = str(
            self.get_parameter(
                'simulation_mode'
            ).value
        )

        if mode != 'inverse':
            return

        try:
            reference = json.loads(msg.data)

            desired_position = self._array(
                reference['position']
            )

            desired_velocity = self._array(
                reference['velocity']
            )

            desired_acceleration = self._array(
                reference['acceleration']
            )

            simulation_time = float(
                reference.get('time', 0.0)
            )

        except (
            json.JSONDecodeError,
            KeyError,
            TypeError,
            ValueError
        ) as error:
            self.get_logger().error(
                f'No se pudo leer /joint_reference: '
                f'{error}'
            )
            return

        if not self.have_state:
            actual_position = (
                desired_position.copy()
            )

            actual_velocity = np.zeros(
                4,
                dtype=float
            )

        else:
            actual_position = self.actual_position
            actual_velocity = self.actual_velocity

        masses = self._array(
            self.get_parameter('masses').value
        )
        lengths = self._array(
            self.get_parameter('lengths').value
        )
        inertias = self._array(
            self.get_parameter('inertias').value
        )
        damping = self._array(
            self.get_parameter('damping').value
        )
        kp = self._array(
            self.get_parameter('kp').value
        )
        kd = self._array(
            self.get_parameter('kd').value
        )
        maximum_torque = self._array(
            self.get_parameter(
                'maximum_torque'
            ).value
        )

        gravity = float(
            self.get_parameter('gravity').value
        )

        torque = inverse_dynamics_control(
            actual_position,
            actual_velocity,
            desired_position,
            desired_velocity,
            desired_acceleration,
            masses,
            lengths,
            inertias,
            damping,
            gravity,
            kp,
            kd
        )

        torque = np.clip(
            torque,
            -maximum_torque,
            maximum_torque
        )

        output_data = {
            'time': simulation_time,
            'simulation_mode': mode,
            'source': 'inverse_dynamics',
            'torques': torque.tolist(),
            'position_error': (
                desired_position
                - actual_position
            ).tolist(),
            'velocity_error': (
                desired_velocity
                - actual_velocity
            ).tolist()
        }

        output_message = String()
        output_message.data = json.dumps(
            output_data
        )

        self.torque_publisher.publish(
            output_message
        )

        if self.counter % 50 == 0:
            torque_text = ', '.join(
                f'{value:.2f}'
                for value in torque
            )

            self.get_logger().info(
                f'Torques inversos [N.m]: '
                f'[{torque_text}]'
            )

        self.counter += 1


def main(args=None):
    rclpy.init(args=args)

    node = InverseDynamicsNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()