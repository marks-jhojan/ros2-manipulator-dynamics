# Dinámica y cinemática de manipuladores con ROS 2

Paquetes de ROS 2 en Python hechos para la universidad. Cada carpeta es un workspace independiente.

| Workspace | Paquete | Qué hace |
|---|---|---|
| `dynamic_robot_ws` | `dynamic_move` | UR5e reducido a 4 GDL: referencia articular, dinámica inversa y directa, estado espacial, visor 3D y gráficas |
| `robot_4dof_ws` | `dynamic` | Manipulador de 4 GDL: referencia, dinámica inversa y directa, visor 3D y gráficas |
| `kinematics_ws` | `kinematic_robot` | UR10 reducido a 2R: cinemática directa e inversa |
| `practices/drone_ws` | `drone_surveillance` | Práctica con publicador, suscriptor y servicio |
| `practices/fab_ws` | `inspection_system` | Práctica de cámara, inspector y paro de emergencia |
| `practices/ros2_celda_ws` | `celda_colaborativa` | Práctica de celda colaborativa con paro de emergencia |

## Uso

```bash
cd dynamic_robot_ws
colcon build && source install/setup.bash
ros2 launch dynamic_move dynamic_robot.launch.py
```

En los otros: `ros2 launch dynamic dynamic_4dof_launch.py`, `ros2 launch kinematic_robot ur10_fk_launch.py` y `ros2 launch kinematic_robot ur10_ik_launch.py`.

Gráficas guardadas en `dynamic_robot_ws/src/dynamic_move/results/`. En esta copia solo se comprobó la sintaxis; no se volvió a compilar.

## English summary

University ROS 2 Python packages: inverse and forward dynamics of a UR5e reduced to 4 DOF and of a generic 4-DOF arm, forward and inverse kinematics of a UR10 reduced to 2R, and three small communication exercises. Only the syntax was checked for this copy.
