import os
from collections import deque

import numpy as np

import matplotlib.pyplot as plt

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class ResponseObserver(Node):
    """
    Genera dos gráficas independientes:

    1. Evolución de las posiciones articulares reales y deseadas.
    2. Evolución cartesiana del efector final en los ejes X, Y y Z.
    """

    def __init__(self):
        super().__init__('response_observer')

        self.number_of_joints = 4
        self.maximum_samples = 1000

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

        self.pose_subscription = self.create_subscription(
            PoseStamped,
            '/end_effector_pose',
            self.pose_callback,
            10
        )

        self.start_time = self.get_clock().now()

        self.current_reference = np.zeros(
            self.number_of_joints,
            dtype=float
        )

        self.current_position = np.zeros(
            self.number_of_joints,
            dtype=float
        )

        self.current_pose = np.zeros(
            3,
            dtype=float
        )

        self.reference_received = False
        self.state_received = False
        self.pose_received = False

        self.time_history = deque(
            maxlen=self.maximum_samples
        )

        self.actual_history = [
            deque(maxlen=self.maximum_samples)
            for _ in range(self.number_of_joints)
        ]

        self.desired_history = [
            deque(maxlen=self.maximum_samples)
            for _ in range(self.number_of_joints)
        ]

        self.cartesian_time_history = deque(
            maxlen=self.maximum_samples
        )

        self.x_history = deque(
            maxlen=self.maximum_samples
        )

        self.y_history = deque(
            maxlen=self.maximum_samples
        )

        self.z_history = deque(
            maxlen=self.maximum_samples
        )

        self.results_directory = os.path.expanduser(
            '~/dynamic_robot_ws/src/dynamic_move/results'
        )

        os.makedirs(
            self.results_directory,
            exist_ok=True
        )

        self.create_joint_figure()
        self.create_cartesian_figure()

        plt.ion()
        plt.show(block=False)

        # Registro de datos a 20 Hz.
        self.record_timer = self.create_timer(
            0.05,
            self.record_data
        )

        # Actualización gráfica a 10 Hz.
        self.plot_timer = self.create_timer(
            0.10,
            self.update_plots
        )

        # Guardado automático cada 5 segundos.
        self.save_timer = self.create_timer(
            5.0,
            self.save_figures
        )

        self.get_logger().info(
            'Response Observer iniciado: dos gráficas separadas activas.'
        )

    def create_joint_figure(self):
        """Crea la figura correspondiente a la evolución articular."""

        self.joint_figure = plt.figure(
            num='Grafica 1 - Evolucion articular',
            figsize=(10, 6)
        )

        self.joint_axis = self.joint_figure.add_subplot(
            111
        )

        self.joint_axis.set_title(
            'Evolución articular del manipulador de 4 GDL'
        )

        self.joint_axis.set_xlabel(
            'Tiempo [s]'
        )

        self.joint_axis.set_ylabel(
            'Posición articular [grados]'
        )

        self.joint_axis.grid(
            True
        )

        self.actual_lines = []
        self.desired_lines = []

        colors = [
            'tab:blue',
            'tab:orange',
            'tab:green',
            'tab:red'
        ]

        for index in range(self.number_of_joints):
            actual_line, = self.joint_axis.plot(
                [],
                [],
                color=colors[index],
                linewidth=2.0,
                label='q{} real'.format(index + 1)
            )

            desired_line, = self.joint_axis.plot(
                [],
                [],
                color=colors[index],
                linewidth=1.5,
                linestyle='--',
                label='q{} deseada'.format(index + 1)
            )

            self.actual_lines.append(
                actual_line
            )

            self.desired_lines.append(
                desired_line
            )

        self.joint_axis.legend(
            loc='upper right',
            ncol=2
        )

        self.joint_information = self.joint_axis.text(
            0.02,
            0.02,
            'Esperando estado y referencia...',
            transform=self.joint_axis.transAxes
        )

        self.joint_figure.tight_layout()

    def create_cartesian_figure(self):
        """Crea la figura del comportamiento espacial del efector."""

        self.cartesian_figure = plt.figure(
            num='Grafica 2 - Comportamiento espacial',
            figsize=(10, 6)
        )

        self.cartesian_axis = self.cartesian_figure.add_subplot(
            111
        )

        self.cartesian_axis.set_title(
            'Comportamiento espacial del efector final'
        )

        self.cartesian_axis.set_xlabel(
            'Tiempo [s]'
        )

        self.cartesian_axis.set_ylabel(
            'Posición cartesiana [m]'
        )

        self.cartesian_axis.grid(
            True
        )

        self.x_line, = self.cartesian_axis.plot(
            [],
            [],
            linewidth=2.0,
            label='Coordenada X'
        )

        self.y_line, = self.cartesian_axis.plot(
            [],
            [],
            linewidth=2.0,
            label='Coordenada Y'
        )

        self.z_line, = self.cartesian_axis.plot(
            [],
            [],
            linewidth=2.0,
            label='Coordenada Z'
        )

        self.cartesian_axis.legend(
            loc='upper right'
        )

        self.cartesian_information = self.cartesian_axis.text(
            0.02,
            0.02,
            'Esperando posición del efector final...',
            transform=self.cartesian_axis.transAxes
        )

        self.cartesian_figure.tight_layout()

    def reference_callback(self, message):
        """Recibe las posiciones articulares deseadas."""

        if len(message.data) < 4:
            return

        self.current_reference = np.asarray(
            message.data[0:4],
            dtype=float
        )

        self.reference_received = True

    def state_callback(self, message):
        """Recibe las posiciones articulares reales."""

        if len(message.position) < self.number_of_joints:
            return

        self.current_position = np.asarray(
            message.position[0:4],
            dtype=float
        )

        self.state_received = True

    def pose_callback(self, message):
        """Recibe la posición tridimensional del efector final."""

        self.current_pose = np.array(
            [
                message.pose.position.x,
                message.pose.position.y,
                message.pose.position.z
            ],
            dtype=float
        )

        self.pose_received = True

    def elapsed_time(self):
        """Calcula el tiempo transcurrido desde el inicio del nodo."""

        current_time = self.get_clock().now()

        return (
            current_time - self.start_time
        ).nanoseconds * 1.0e-9

    def record_data(self):
        """Almacena las variables recibidas desde los tópicos ROS2."""

        current_time = self.elapsed_time()

        if self.reference_received and self.state_received:
            self.time_history.append(
                current_time
            )

            for index in range(self.number_of_joints):
                self.actual_history[index].append(
                    np.rad2deg(
                        self.current_position[index]
                    )
                )

                self.desired_history[index].append(
                    np.rad2deg(
                        self.current_reference[index]
                    )
                )

        if self.pose_received:
            self.cartesian_time_history.append(
                current_time
            )

            self.x_history.append(
                self.current_pose[0]
            )

            self.y_history.append(
                self.current_pose[1]
            )

            self.z_history.append(
                self.current_pose[2]
            )

    def update_plots(self):
        """Actualiza las dos figuras sin mezclarlas."""

        if len(self.time_history) > 1:
            time_values = np.asarray(
                self.time_history,
                dtype=float
            )

            for index in range(self.number_of_joints):
                self.actual_lines[index].set_data(
                    time_values,
                    np.asarray(
                        self.actual_history[index],
                        dtype=float
                    )
                )

                self.desired_lines[index].set_data(
                    time_values,
                    np.asarray(
                        self.desired_history[index],
                        dtype=float
                    )
                )

            self.joint_axis.relim()
            self.joint_axis.autoscale_view()

            position_error = np.rad2deg(
                self.current_reference
                - self.current_position
            )

            self.joint_information.set_text(
                'Error actual [°]: '
                'q1={:.3f}, q2={:.3f}, q3={:.3f}, q4={:.3f}'.format(
                    position_error[0],
                    position_error[1],
                    position_error[2],
                    position_error[3]
                )
            )

            self.joint_figure.canvas.draw_idle()
            self.joint_figure.canvas.flush_events()

        if len(self.cartesian_time_history) > 1:
            cartesian_time = np.asarray(
                self.cartesian_time_history,
                dtype=float
            )

            self.x_line.set_data(
                cartesian_time,
                np.asarray(
                    self.x_history,
                    dtype=float
                )
            )

            self.y_line.set_data(
                cartesian_time,
                np.asarray(
                    self.y_history,
                    dtype=float
                )
            )

            self.z_line.set_data(
                cartesian_time,
                np.asarray(
                    self.z_history,
                    dtype=float
                )
            )

            self.cartesian_axis.relim()
            self.cartesian_axis.autoscale_view()

            self.cartesian_information.set_text(
                'Posición actual: '
                'X={:.3f} m, Y={:.3f} m, Z={:.3f} m'.format(
                    self.current_pose[0],
                    self.current_pose[1],
                    self.current_pose[2]
                )
            )

            self.cartesian_figure.canvas.draw_idle()
            self.cartesian_figure.canvas.flush_events()

    def save_figures(self):
        """Guarda automáticamente las dos gráficas solicitadas."""

        if len(self.time_history) > 10:
            joint_path = os.path.join(
                self.results_directory,
                'grafica_1_evolucion_articular.png'
            )

            self.joint_figure.savefig(
                joint_path,
                dpi=200,
                bbox_inches='tight'
            )

        if len(self.cartesian_time_history) > 10:
            cartesian_path = os.path.join(
                self.results_directory,
                'grafica_2_comportamiento_espacial.png'
            )

            self.cartesian_figure.savefig(
                cartesian_path,
                dpi=200,
                bbox_inches='tight'
            )

    def destroy_node(self):
        """Guarda los resultados finales y cierra Matplotlib."""

        self.save_figures()

        plt.ioff()
        plt.close(self.joint_figure)
        plt.close(self.cartesian_figure)

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = ResponseObserver()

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

