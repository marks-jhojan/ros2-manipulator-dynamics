import json
from collections import deque

import matplotlib.pyplot as plt
import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class PlotterNode(Node):
    def __init__(self):
        super().__init__('plotter_node')

        self.state_subscription = self.create_subscription(
            String,
            '/joint_states',
            self.state_callback,
            10
        )

        self.pose_subscription = self.create_subscription(
            String,
            '/end_effector_pose',
            self.pose_callback,
            10
        )

        self.declare_parameter('update_period', 0.10)
        self.declare_parameter('maximum_history_points', 1000)

        maximum_points = int(
            self.get_parameter(
                'maximum_history_points'
            ).value
        )

        self.joint_time = deque(
            maxlen=maximum_points
        )

        self.actual_joint_history = [
            deque(maxlen=maximum_points)
            for _ in range(4)
        ]

        self.desired_joint_history = [
            deque(maxlen=maximum_points)
            for _ in range(4)
        ]

        self.spatial_time = deque(
            maxlen=maximum_points
        )

        self.actual_spatial_history = [
            deque(maxlen=maximum_points)
            for _ in range(3)
        ]

        self.desired_spatial_history = [
            deque(maxlen=maximum_points)
            for _ in range(3)
        ]

        self.spatial_error_history = deque(
            maxlen=maximum_points
        )

        self.mode = 'inverse'

        plt.ion()

        self.joint_figure = plt.figure(
            'Gráfica 1 - Evolución articular',
            figsize=(8, 5)
        )

        self.joint_axis = (
            self.joint_figure.add_subplot(111)
        )

        self.spatial_figure = plt.figure(
            'Gráfica 2 - Comportamiento espacial',
            figsize=(8, 5)
        )

        self.spatial_axis = (
            self.spatial_figure.add_subplot(111)
        )

        plt.show(block=False)

        update_period = float(
            self.get_parameter(
                'update_period'
            ).value
        )

        self.timer = self.create_timer(
            update_period,
            self.update_plots
        )

        self.get_logger().info(
            'Nodo graficador iniciado con dos figuras separadas.'
        )

    def state_callback(self, msg):
        try:
            data = json.loads(msg.data)

            time_value = float(
                data['time']
            )

            actual_position_deg = np.degrees(
                np.asarray(
                    data['position'],
                    dtype=float
                )
            )

            desired_position_deg = np.degrees(
                np.asarray(
                    data['desired_position'],
                    dtype=float
                )
            )

            self.mode = str(
                data.get(
                    'simulation_mode',
                    'inverse'
                )
            )

        except (
            json.JSONDecodeError,
            KeyError,
            TypeError,
            ValueError
        ) as error:
            self.get_logger().error(
                f'No se pudo leer /joint_states: {error}'
            )
            return

        self.joint_time.append(
            time_value
        )

        for index in range(4):
            self.actual_joint_history[index].append(
                actual_position_deg[index]
            )

            self.desired_joint_history[index].append(
                desired_position_deg[index]
            )

    def pose_callback(self, msg):
        try:
            data = json.loads(msg.data)

            time_value = float(
                data['time']
            )

            actual_position = np.asarray(
                data['actual_position'],
                dtype=float
            )

            desired_position = np.asarray(
                data['desired_position'],
                dtype=float
            )

            spatial_error = float(
                data['spatial_error']
            )

        except (
            json.JSONDecodeError,
            KeyError,
            TypeError,
            ValueError
        ) as error:
            self.get_logger().error(
                f'No se pudo leer /end_effector_pose: {error}'
            )
            return

        self.spatial_time.append(
            time_value
        )

        for index in range(3):
            self.actual_spatial_history[index].append(
                actual_position[index]
            )

            self.desired_spatial_history[index].append(
                desired_position[index]
            )

        self.spatial_error_history.append(
            spatial_error
        )

    def update_plots(self):
        mode_text = (
            'directo'
            if self.mode == 'direct'
            else 'inverso'
        )

        self.update_joint_plot(mode_text)
        self.update_spatial_plot(mode_text)

        plt.pause(0.001)

    def update_joint_plot(self, mode_text):
        if len(self.joint_time) < 2:
            return

        if not plt.fignum_exists(
            self.joint_figure.number
        ):
            return

        self.joint_axis.clear()

        time_values = list(
            self.joint_time
        )

        colors = [
            'tab:blue',
            'tab:orange',
            'tab:green',
            'tab:red'
        ]

        for index in range(4):
            self.joint_axis.plot(
                time_values,
                list(
                    self.actual_joint_history[index]
                ),
                color=colors[index],
                linewidth=2,
                label=f'q{index + 1} real'
            )

            if self.mode == 'inverse':
                self.joint_axis.plot(
                    time_values,
                    list(
                        self.desired_joint_history[index]
                    ),
                    color=colors[index],
                    linestyle='--',
                    linewidth=1.2,
                    label=f'q{index + 1} deseada'
                )

        self.joint_axis.set_title(
            'Gráfica 1: evolución articular '
            f'- modo {mode_text}'
        )

        self.joint_axis.set_xlabel(
            'Tiempo [s]'
        )

        self.joint_axis.set_ylabel(
            'Posición articular [deg]'
        )

        self.joint_axis.grid(True)

        self.joint_axis.legend(
            loc='upper right',
            ncol=2 if self.mode == 'inverse' else 1,
            fontsize=7
        )

        self.joint_figure.tight_layout()
        self.joint_figure.canvas.draw_idle()
        self.joint_figure.canvas.flush_events()

    def update_spatial_plot(self, mode_text):
        if len(self.spatial_time) < 2:
            return

        if not plt.fignum_exists(
            self.spatial_figure.number
        ):
            return

        self.spatial_axis.clear()

        time_values = list(
            self.spatial_time
        )

        coordinate_names = [
            'x',
            'y',
            'z'
        ]

        colors = [
            'tab:blue',
            'tab:orange',
            'tab:green'
        ]

        for index in range(3):
            self.spatial_axis.plot(
                time_values,
                list(
                    self.actual_spatial_history[index]
                ),
                color=colors[index],
                linewidth=2,
                label=f'{coordinate_names[index]} real'
            )

            if self.mode == 'inverse':
                self.spatial_axis.plot(
                    time_values,
                    list(
                        self.desired_spatial_history[index]
                    ),
                    color=colors[index],
                    linestyle='--',
                    linewidth=1.2,
                    label=(
                        f'{coordinate_names[index]} deseada'
                    )
                )

        if self.mode == 'inverse':
            self.spatial_axis.plot(
                time_values,
                list(
                    self.spatial_error_history
                ),
                color='black',
                linestyle=':',
                linewidth=2,
                label='Error espacial [m]'
            )

        self.spatial_axis.set_title(
            'Gráfica 2: comportamiento espacial '
            f'del efector final - modo {mode_text}'
        )

        self.spatial_axis.set_xlabel(
            'Tiempo [s]'
        )

        if self.mode == 'inverse':
            self.spatial_axis.set_ylabel(
                'Posición / error [m]'
            )
        else:
            self.spatial_axis.set_ylabel(
                'Posición [m]'
            )

        self.spatial_axis.grid(True)

        self.spatial_axis.legend(
            loc='upper right',
            ncol=2 if self.mode == 'inverse' else 1,
            fontsize=7
        )

        self.spatial_figure.tight_layout()
        self.spatial_figure.canvas.draw_idle()
        self.spatial_figure.canvas.flush_events()


def main(args=None):
    rclpy.init(args=args)

    node = PlotterNode()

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