import json

import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

from dynamic.robot_model import (
    direct_dynamics,
    forward_kinematics,
    gravity_vector,
)


class ForwardDynamicsNode(Node):
    def __init__(self):
        super().__init__('forward_dynamics_node')

        self.torque_subscription = self.create_subscription(
            String,
            '/joint_torques',
            self.torque_callback,
            10,
        )

        self.reference_subscription = self.create_subscription(
            String,
            '/joint_reference',
            self.reference_callback,
            10,
        )

        self.state_publisher = self.create_publisher(
            String,
            '/joint_states',
            10,
        )

        self.pose_publisher = self.create_publisher(
            String,
            '/end_effector_pose',
            10,
        )

        self.trajectory_publisher = self.create_publisher(
            String,
            '/trajectory_history',
            10,
        )

        self.simulation_state_publisher = self.create_publisher(
            String,
            '/simulation_state',
            10,
        )

        self.stop_service = self.create_service(
            SetBool,
            '/emergency_stop',
            self.emergency_stop_callback,
        )

        self.declare_parameter('simulation_mode', 'inverse')
        self.declare_parameter('timer_period', 0.02)
        self.declare_parameter('gravity', 9.81)
        self.declare_parameter('masses', [2.0, 1.6, 1.2, 0.8])
        self.declare_parameter('lengths', [0.25, 0.30, 0.22, 0.18])
        self.declare_parameter('inertias', [0.060, 0.050, 0.030, 0.020])
        self.declare_parameter('damping', [0.12, 0.10, 0.08, 0.05])
        self.declare_parameter(
            'initial_positions_deg',
            [0.0, 20.0, -20.0, 10.0],
        )
        self.declare_parameter(
            'maximum_joint_velocity',
            [2.5, 2.2, 2.0, 1.8],
        )
        self.declare_parameter(
            'maximum_joint_acceleration',
            [8.0, 7.0, 6.0, 5.0],
        )
        self.declare_parameter(
            'joint_min_deg',
            [-90.0, -30.0, -80.0, -60.0],
        )
        self.declare_parameter(
            'joint_max_deg',
            [90.0, 80.0, 80.0, 60.0],
        )
        self.declare_parameter('maximum_trajectory_points', 1500)

        # Ganancias de estabilización exclusivas del modo directo.
        # Representan un soporte articular tipo resorte-amortiguador.
        self.declare_parameter(
            'direct_hold_kp',
            [0.8, 2.0, 1.2, 0.5],
        )
        self.declare_parameter(
            'direct_hold_kd',
            [0.35, 0.8, 0.5, 0.25],
        )

        self.timer_period = float(
            self.get_parameter('timer_period').value
        )

        initial_positions_deg = self._array(
            self.get_parameter('initial_positions_deg').value
        )

        self.position = np.radians(initial_positions_deg)
        self.equilibrium_position = self.position.copy()

        self.velocity = np.zeros(4, dtype=float)
        self.acceleration = np.zeros(4, dtype=float)

        # Torque recibido por /joint_torques.
        self.commanded_torque = np.zeros(4, dtype=float)

        # Torque total que realmente entra al modelo dinámico.
        self.applied_torque = np.zeros(4, dtype=float)

        self.desired_position = self.position.copy()
        self.desired_velocity = np.zeros(4, dtype=float)
        self.desired_acceleration = np.zeros(4, dtype=float)

        self.have_torque = False
        self.paused = False
        self.simulation_time = 0.0
        self.counter = 0

        lengths = self._array(
            self.get_parameter('lengths').value
        )

        initial_frames = forward_kinematics(
            self.position,
            lengths,
        )

        self.trajectory = [initial_frames[-1].tolist()]

        self.timer = self.create_timer(
            self.timer_period,
            self.update_simulation,
        )

        self.get_logger().info(
            'Nodo de dinámica directa iniciado.'
        )
        self.get_logger().info(
            'Servicio disponible: /emergency_stop'
        )

    @staticmethod
    def _array(values):
        return np.asarray(values, dtype=float)

    def torque_callback(self, msg):
        try:
            data = json.loads(msg.data)
            torque = self._array(data['torques'])

            if torque.shape != (4,):
                raise ValueError(
                    'El vector de torque debe contener cuatro valores.'
                )

            self.commanded_torque = torque
            self.have_torque = True

        except (
            json.JSONDecodeError,
            KeyError,
            TypeError,
            ValueError,
        ) as error:
            self.get_logger().error(
                f'No se pudo leer /joint_torques: {error}'
            )

    def reference_callback(self, msg):
        try:
            data = json.loads(msg.data)

            self.desired_position = self._array(
                data['position']
            )
            self.desired_velocity = self._array(
                data['velocity']
            )
            self.desired_acceleration = self._array(
                data['acceleration']
            )

        except (
            json.JSONDecodeError,
            KeyError,
            TypeError,
            ValueError,
        ) as error:
            self.get_logger().error(
                f'No se pudo leer /joint_reference: {error}'
            )

    def emergency_stop_callback(self, request, response):
        self.paused = bool(request.data)
        response.success = True

        if self.paused:
            response.message = 'Simulación dinámica detenida.'
            self.get_logger().warn(
                'Parada de emergencia activada.'
            )
        else:
            response.message = 'Simulación dinámica reanudada.'
            self.get_logger().info(
                'Parada de emergencia liberada.'
            )

        return response

    def update_simulation(self):
        mode = str(
            self.get_parameter('simulation_mode').value
        )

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

        gravity = float(
            self.get_parameter('gravity').value
        )

        maximum_velocity = self._array(
            self.get_parameter('maximum_joint_velocity').value
        )
        maximum_acceleration = self._array(
            self.get_parameter('maximum_joint_acceleration').value
        )

        joint_minimum = np.radians(
            self._array(
                self.get_parameter('joint_min_deg').value
            )
        )
        joint_maximum = np.radians(
            self._array(
                self.get_parameter('joint_max_deg').value
            )
        )

        if not self.paused and self.have_torque:
            if mode == 'direct':
                hold_kp = self._array(
                    self.get_parameter('direct_hold_kp').value
                )
                hold_kd = self._array(
                    self.get_parameter('direct_hold_kd').value
                )

                gravity_compensation = gravity_vector(
                    self.position,
                    masses,
                    lengths,
                    gravity,
                )

                restoring_torque = (
                    hold_kp
                    * (self.equilibrium_position - self.position)
                    - hold_kd * self.velocity
                )

                # El torque de excitación se suma a una compensación
                # de gravedad y a un soporte elástico-amortiguado.
                self.applied_torque = (
                    gravity_compensation
                    + restoring_torque
                    + self.commanded_torque
                )
            else:
                self.applied_torque = self.commanded_torque.copy()

            acceleration = direct_dynamics(
                self.position,
                self.velocity,
                self.applied_torque,
                masses,
                lengths,
                inertias,
                damping,
                gravity,
            )

            self.acceleration = np.clip(
                acceleration,
                -maximum_acceleration,
                maximum_acceleration,
            )

            # Integración semiimplícita de Euler.
            self.velocity = (
                self.velocity
                + self.acceleration * self.timer_period
            )

            self.velocity = np.clip(
                self.velocity,
                -maximum_velocity,
                maximum_velocity,
            )

            self.position = (
                self.position
                + self.velocity * self.timer_period
            )

            below_limit = self.position < joint_minimum
            above_limit = self.position > joint_maximum
            limit_mask = np.logical_or(
                below_limit,
                above_limit,
            )

            self.position = np.clip(
                self.position,
                joint_minimum,
                joint_maximum,
            )

            self.velocity[limit_mask] = 0.0
            self.acceleration[limit_mask] = 0.0

            self.simulation_time += self.timer_period

        frames = forward_kinematics(
            self.position,
            lengths,
        )

        desired_frames = forward_kinematics(
            self.desired_position,
            lengths,
        )

        end_effector = frames[-1]
        desired_end_effector = desired_frames[-1]

        spatial_error = float(
            np.linalg.norm(
                desired_end_effector - end_effector
            )
        )

        if not self.paused:
            self.trajectory.append(end_effector.tolist())

            maximum_points = int(
                self.get_parameter(
                    'maximum_trajectory_points'
                ).value
            )

            if len(self.trajectory) > maximum_points:
                self.trajectory = self.trajectory[-maximum_points:]

        status = 'paused' if self.paused else 'running'

        state_data = {
            'time': self.simulation_time,
            'simulation_mode': mode,
            'status': status,
            'position': self.position.tolist(),
            'velocity': self.velocity.tolist(),
            'acceleration': self.acceleration.tolist(),
            'position_deg': np.degrees(
                self.position
            ).tolist(),
            'commanded_torques': self.commanded_torque.tolist(),
            'torques': self.applied_torque.tolist(),
            'desired_position': self.desired_position.tolist(),
            'desired_velocity': self.desired_velocity.tolist(),
            'desired_acceleration': self.desired_acceleration.tolist(),
            'desired_position_deg': np.degrees(
                self.desired_position
            ).tolist(),
            'frames': frames.tolist(),
        }

        state_message = String()
        state_message.data = json.dumps(state_data)
        self.state_publisher.publish(state_message)

        pose_data = {
            'time': self.simulation_time,
            'simulation_mode': mode,
            'actual_position': end_effector.tolist(),
            'desired_position': desired_end_effector.tolist(),
            'spatial_error': spatial_error,
        }

        pose_message = String()
        pose_message.data = json.dumps(pose_data)
        self.pose_publisher.publish(pose_message)

        if self.counter % 5 == 0:
            trajectory_data = {
                'time': self.simulation_time,
                'points': self.trajectory,
            }

            trajectory_message = String()
            trajectory_message.data = json.dumps(
                trajectory_data
            )
            self.trajectory_publisher.publish(
                trajectory_message
            )

        simulation_data = {
            'time': self.simulation_time,
            'simulation_mode': mode,
            'status': status,
            'torque_source_available': self.have_torque,
        }

        simulation_message = String()
        simulation_message.data = json.dumps(
            simulation_data
        )
        self.simulation_state_publisher.publish(
            simulation_message
        )

        if self.counter % 50 == 0:
            q_text = ', '.join(
                f'{value:.1f}'
                for value in np.degrees(self.position)
            )

            self.get_logger().info(
                f'Estado {mode}: q=[{q_text}] deg, '
                f'error espacial={spatial_error:.4f} m'
            )

        self.counter += 1


def main(args=None):
    rclpy.init(args=args)
    node = ForwardDynamicsNode()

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