import json

import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class ReferenceGeneratorNode(Node):
    def __init__(self):
        super().__init__('reference_generator_node')

        self.reference_publisher = self.create_publisher(
            String,
            '/joint_reference',
            10
        )

        self.torque_publisher = self.create_publisher(
            String,
            '/joint_torques',
            10
        )

        self.declare_parameter(
            'simulation_mode',
            'inverse'
        )
        self.declare_parameter(
            'timer_period',
            0.02
        )
        self.declare_parameter(
            'offsets_deg',
            [0.0, 20.0, -20.0, 10.0]
        )
        self.declare_parameter(
            'amplitudes_deg',
            [25.0, 18.0, 15.0, 10.0]
        )
        self.declare_parameter(
            'angular_frequencies',
            [0.35, 0.45, 0.55, 0.65]
        )
        self.declare_parameter(
            'phase_offsets',
            [0.0, 0.7, 1.4, 2.1]
        )
        self.declare_parameter(
            'direct_torque_bias',
            [0.0, 10.0, 3.5, 0.7]
        )
        self.declare_parameter(
            'direct_torque_amplitudes',
            [1.5, 3.0, 1.5, 0.5]
        )

        self.simulation_time = 0.0
        self.counter = 0

        self.timer_period = float(
            self.get_parameter(
                'timer_period'
            ).value
        )

        self.timer = self.create_timer(
            self.timer_period,
            self.publish_reference
        )

        self.get_logger().info(
            'Nodo generador de referencia iniciado.'
        )

    @staticmethod
    def _array(values):
        return np.asarray(values, dtype=float)

    def publish_reference(self):
        mode = str(
            self.get_parameter(
                'simulation_mode'
            ).value
        )

        offsets = np.radians(
            self._array(
                self.get_parameter(
                    'offsets_deg'
                ).value
            )
        )

        amplitudes = np.radians(
            self._array(
                self.get_parameter(
                    'amplitudes_deg'
                ).value
            )
        )

        frequencies = self._array(
            self.get_parameter(
                'angular_frequencies'
            ).value
        )

        phases = self._array(
            self.get_parameter(
                'phase_offsets'
            ).value
        )

        argument = (
            frequencies * self.simulation_time
            + phases
        )

        if mode == 'inverse':
            desired_position = (
                offsets
                + amplitudes * np.sin(argument)
            )

            desired_velocity = (
                amplitudes
                * frequencies
                * np.cos(argument)
            )

            desired_acceleration = (
                -amplitudes
                * frequencies ** 2
                * np.sin(argument)
            )

            reference_active = True

        else:
            desired_position = offsets.copy()
            desired_velocity = np.zeros(
                4,
                dtype=float
            )
            desired_acceleration = np.zeros(
                4,
                dtype=float
            )

            reference_active = False

        reference_message = {
            'time': self.simulation_time,
            'simulation_mode': mode,
            'reference_active': reference_active,
            'position': desired_position.tolist(),
            'velocity': desired_velocity.tolist(),
            'acceleration': desired_acceleration.tolist(),
            'position_deg': np.degrees(
                desired_position
            ).tolist()
        }

        ros_message = String()
        ros_message.data = json.dumps(
            reference_message
        )

        self.reference_publisher.publish(
            ros_message
        )

        if mode == 'direct':
            bias = self._array(
                self.get_parameter(
                    'direct_torque_bias'
                ).value
            )

            torque_amplitude = self._array(
                self.get_parameter(
                    'direct_torque_amplitudes'
                ).value
            )

            direct_torque = (
                bias
                + torque_amplitude
                * np.sin(argument)
            )

            torque_message = {
                'time': self.simulation_time,
                'simulation_mode': mode,
                'source': 'direct_excitation',
                'torques': direct_torque.tolist()
            }

            torque_ros_message = String()
            torque_ros_message.data = json.dumps(
                torque_message
            )

            self.torque_publisher.publish(
                torque_ros_message
            )

        if self.counter % 50 == 0:
            if mode == 'inverse':
                q_text = ', '.join(
                    f'{value:.1f}'
                    for value in np.degrees(
                        desired_position
                    )
                )

                self.get_logger().info(
                    f'Referencia inversa [deg]: '
                    f'[{q_text}]'
                )

            else:
                self.get_logger().info(
                    'Publicando excitación de torques '
                    'para dinámica directa.'
                )

        self.simulation_time += self.timer_period
        self.counter += 1


def main(args=None):
    rclpy.init(args=args)

    node = ReferenceGeneratorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()