import json

import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from dynamic.robot_model import forward_kinematics


class Visualizer3DNode(Node):
    def __init__(self):
        super().__init__('visualizer_3d_node')

        self.state_subscription = self.create_subscription(
            String,
            '/joint_states',
            self.state_callback,
            10
        )

        self.trajectory_subscription = self.create_subscription(
            String,
            '/trajectory_history',
            self.trajectory_callback,
            10
        )

        self.declare_parameter('update_period', 0.05)
        self.declare_parameter('maximum_trajectory_points', 1500)
        self.declare_parameter(
            'lengths',
            [0.25, 0.30, 0.22, 0.18]
        )

        self.frames = None
        self.desired_position = None
        self.trajectory = np.empty((0, 3), dtype=float)

        self.mode = 'inverse'
        self.status = 'waiting'
        self.simulation_time = 0.0
        self.first_state_received = False

        plt.ion()

        self.figure = plt.figure(
            num='Visualización 3D - Robot dinámico de 4 GDL',
            figsize=(9, 7)
        )

        self.axis = self.figure.add_subplot(
            111,
            projection='3d'
        )

        self.configure_waiting_plot()

        plt.show(block=False)
        plt.pause(0.10)

        update_period = float(
            self.get_parameter('update_period').value
        )

        self.timer = self.create_timer(
            update_period,
            self.update_plot
        )

        self.get_logger().info(
            'Nodo visualizador 3D iniciado.'
        )

    @staticmethod
    def to_array(values):
        return np.asarray(values, dtype=float)

    def configure_waiting_plot(self):
        self.axis.set_title(
            'Esperando datos del manipulador...'
        )
        self.axis.set_xlabel('X [m]')
        self.axis.set_ylabel('Y [m]')
        self.axis.set_zlabel('Z [m]')

        self.axis.set_xlim(-0.85, 0.85)
        self.axis.set_ylim(-0.85, 0.85)
        self.axis.set_zlim(-0.20, 1.05)

        self.axis.grid(True)
        self.figure.tight_layout()

    def state_callback(self, msg):
        try:
            data = json.loads(msg.data)

            frames = self.to_array(
                data.get('frames', [])
            )

            if frames.shape != (5, 3):
                self.get_logger().warning(
                    'Los frames recibidos no tienen forma (5, 3). '
                    f'Forma recibida: {frames.shape}'
                )
                return

            desired_position = self.to_array(
                data.get(
                    'desired_position',
                    [0.0, 0.0, 0.0, 0.0]
                )
            )

            if desired_position.shape != (4,):
                self.get_logger().warning(
                    'La posición deseada no contiene cuatro valores.'
                )
                return

            self.frames = frames
            self.desired_position = desired_position

            self.mode = str(
                data.get('simulation_mode', 'inverse')
            )

            self.status = str(
                data.get('status', 'running')
            )

            self.simulation_time = float(
                data.get('time', 0.0)
            )

            if not self.first_state_received:
                self.first_state_received = True
                self.get_logger().info(
                    'Primer estado recibido correctamente.'
                )

        except (
            json.JSONDecodeError,
            TypeError,
            ValueError
        ) as error:
            self.get_logger().error(
                f'Error al leer /joint_states: {error}'
            )

    def trajectory_callback(self, msg):
        try:
            data = json.loads(msg.data)

            points = data.get('points', [])

            maximum_points = int(
                self.get_parameter(
                    'maximum_trajectory_points'
                ).value
            )

            points = points[-maximum_points:]

            if len(points) == 0:
                self.trajectory = np.empty(
                    (0, 3),
                    dtype=float
                )
                return

            trajectory = self.to_array(points)

            if (
                trajectory.ndim != 2
                or trajectory.shape[1] != 3
            ):
                self.get_logger().warning(
                    'La trayectoria recibida no tiene formato Nx3.'
                )
                return

            self.trajectory = trajectory

        except (
            json.JSONDecodeError,
            TypeError,
            ValueError
        ) as error:
            self.get_logger().error(
                f'Error al leer /trajectory_history: {error}'
            )

    def update_plot(self):
        if not plt.fignum_exists(self.figure.number):
            return

        if self.frames is None:
            self.figure.canvas.draw_idle()
            self.figure.canvas.flush_events()
            plt.pause(0.001)
            return

        self.axis.clear()

        x = self.frames[:, 0]
        y = self.frames[:, 1]
        z = self.frames[:, 2]

        self.axis.plot(
            x,
            y,
            z,
            color='royalblue',
            linewidth=5,
            marker='o',
            markersize=8,
            label='Manipulador 4 GDL'
        )

        self.axis.scatter(
            x[0],
            y[0],
            z[0],
            color='black',
            marker='s',
            s=100,
            label='Base fija'
        )

        self.axis.scatter(
            x[-1],
            y[-1],
            z[-1],
            color='darkorange',
            marker='o',
            s=110,
            label='Efector final'
        )

        if len(self.trajectory) >= 2:
            self.axis.plot(
                self.trajectory[:, 0],
                self.trajectory[:, 1],
                self.trajectory[:, 2],
                color='crimson',
                linewidth=2.5,
                label='Trayectoria recorrida'
            )

        # La referencia y el error solo tienen sentido
        # durante la dinámica inversa.
        if (
            self.mode == 'inverse'
            and self.desired_position is not None
        ):
            lengths = self.to_array(
                self.get_parameter('lengths').value
            )

            desired_frames = forward_kinematics(
                self.desired_position,
                lengths
            )

            desired_tool = desired_frames[-1]

            self.axis.scatter(
                desired_tool[0],
                desired_tool[1],
                desired_tool[2],
                color='limegreen',
                marker='x',
                s=130,
                linewidths=3,
                label='Referencia espacial'
            )

            self.axis.plot(
                [x[-1], desired_tool[0]],
                [y[-1], desired_tool[1]],
                [z[-1], desired_tool[2]],
                color='gray',
                linestyle='--',
                linewidth=1.5,
                label='Error espacial'
            )

        point_names = [
            'Base',
            'Hombro',
            'Codo',
            'Muñeca',
            'Efector'
        ]

        for index, name in enumerate(point_names):
            self.axis.text(
                x[index] + 0.015,
                y[index] + 0.015,
                z[index] + 0.015,
                name,
                fontsize=8
            )

        mode_text = (
            'directa'
            if self.mode == 'direct'
            else 'inversa'
        )

        status_text = {
            'running': 'ejecutando',
            'paused': 'pausada',
            'waiting': 'esperando'
        }.get(self.status, self.status)

        self.axis.set_title(
            'Manipulador serial 4R — '
            f'Dinámica {mode_text}\n'
            f't = {self.simulation_time:.2f} s '
            f'| estado = {status_text}'
        )

        self.axis.set_xlabel('X [m]')
        self.axis.set_ylabel('Y [m]')
        self.axis.set_zlabel('Z [m]')

        self.axis.set_xlim(-0.85, 0.85)
        self.axis.set_ylim(-0.85, 0.85)
        self.axis.set_zlim(-0.20, 1.05)

        self.axis.grid(True)

        self.axis.legend(
            loc='upper left',
            fontsize=8
        )

        try:
            self.axis.set_box_aspect(
                (1.0, 1.0, 0.9)
            )
        except AttributeError:
            pass

        self.figure.tight_layout()
        self.figure.canvas.draw_idle()
        self.figure.canvas.flush_events()

        plt.pause(0.001)


def main(args=None):
    rclpy.init(args=args)

    node = Visualizer3DNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

        plt.close('all')


if __name__ == '__main__':
    main()