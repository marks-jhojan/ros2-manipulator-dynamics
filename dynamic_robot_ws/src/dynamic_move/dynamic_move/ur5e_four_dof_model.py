import numpy as np


class UR5eFourDOFModel:
    """
    Modelo cinemático y dinámico reducido a los primeros cuatro
    grados de libertad del robot industrial colaborativo UR5e.
    """

    def __init__(self):
        self.n = 4
        self.gravity = 9.81

        # Transformaciones fijas entre las primeras cuatro
        # articulaciones del UR5e.
        self.origin_xyz = [
            np.array([0.0, 0.0, 0.1625], dtype=float),
            np.array([0.0, 0.0, 0.0], dtype=float),
            np.array([-0.4250, 0.0, 0.0], dtype=float),
            np.array([-0.3922, 0.0, 0.1333], dtype=float),
        ]

        self.origin_rpy = [
            np.array([0.0, 0.0, 0.0], dtype=float),
            np.array([np.pi / 2.0, 0.0, 0.0], dtype=float),
            np.array([0.0, 0.0, 0.0], dtype=float),
            np.array([0.0, 0.0, 0.0], dtype=float),
        ]

        # Masas oficiales de los primeros cuatro cuerpos:
        # shoulder, upper_arm, forearm y wrist_1.
        self.masses = np.array(
            [3.761, 8.058, 2.846, 1.370],
            dtype=float,
        )

        # Centros de masa expresados en el sistema de referencia
        # local de cada eslabón.
        self.com_local = [
            np.array(
                [0.0, -0.00193, -0.02561],
                dtype=float,
            ),
            np.array(
                [-0.2125, 0.0, 0.11336],
                dtype=float,
            ),
            np.array(
                [-0.2422, 0.0, 0.0265],
                dtype=float,
            ),
            np.array(
                [0.0, -0.01634, -0.0018],
                dtype=float,
            ),
        ]

        # Orientación de los marcos principales de inercia.
        self.inertia_rpy = [
            np.array(
                [np.pi / 2.0, 0.0, 0.0],
                dtype=float,
            ),
            np.array(
                [0.0, 0.0, 0.0],
                dtype=float,
            ),
            np.array(
                [0.0, 0.0, 0.0],
                dtype=float,
            ),
            np.array(
                [np.pi / 2.0, 0.0, 0.0],
                dtype=float,
            ),
        ]

        # Tensores de inercia de los primeros cuatro cuerpos.
        self.inertia_tensor = [
            np.array(
                [
                    [0.00700210, 0.00000073, -0.00001053],
                    [0.00000073, 0.00648091, 0.00049994],
                    [-0.00001053, 0.00049994, 0.00657286],
                ],
                dtype=float,
            ),
            np.array(
                [
                    [0.01505885, -0.00005400, 0.00000563],
                    [-0.00005400, 0.33388086, -0.00000181],
                    [0.00000563, -0.00000181, 0.33247207],
                ],
                dtype=float,
            ),
            np.array(
                [
                    [0.00399632, -0.00001365, 0.00137272],
                    [-0.00001365, 0.07879254, -0.00000660],
                    [0.00137272, -0.00000660, 0.07848510],
                ],
                dtype=float,
            ),
            np.array(
                [
                    [0.00165491, -0.00000282, -0.00000438],
                    [-0.00000282, 0.00135962, 0.00010157],
                    [-0.00000438, 0.00010157, 0.00126279],
                ],
                dtype=float,
            ),
        ]

        # Fricción viscosa simplificada de cada articulación.
        self.damping = np.array(
            [0.35, 0.45, 0.30, 0.12],
            dtype=float,
        )

        # Límites de torque para evitar valores no físicos
        # durante la integración numérica.
        self.torque_limits = np.array(
            [80.0, 80.0, 50.0, 20.0],
            dtype=float,
        )

        # Extensión desde wrist_1 hasta la siguiente sección
        # del UR5e. Se utilizará como efector final reducido.
        self.tool_offset = np.array(
            [0.0, -0.0997, 0.0],
            dtype=float,
        )

    @staticmethod
    def rotation_x(angle):
        """Matriz de rotación alrededor del eje X."""

        cosine = np.cos(angle)
        sine = np.sin(angle)

        return np.array(
            [
                [1.0, 0.0, 0.0],
                [0.0, cosine, -sine],
                [0.0, sine, cosine],
            ],
            dtype=float,
        )

    @staticmethod
    def rotation_y(angle):
        """Matriz de rotación alrededor del eje Y."""

        cosine = np.cos(angle)
        sine = np.sin(angle)

        return np.array(
            [
                [cosine, 0.0, sine],
                [0.0, 1.0, 0.0],
                [-sine, 0.0, cosine],
            ],
            dtype=float,
        )

    @staticmethod
    def rotation_z(angle):
        """Matriz de rotación alrededor del eje Z."""

        cosine = np.cos(angle)
        sine = np.sin(angle)

        return np.array(
            [
                [cosine, -sine, 0.0],
                [sine, cosine, 0.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=float,
        )

    @classmethod
    def rotation_rpy(cls, rpy):
        """Obtiene una matriz de rotación a partir de roll, pitch y yaw."""

        roll, pitch, yaw = rpy

        return (
            cls.rotation_z(yaw)
            .dot(cls.rotation_y(pitch))
            .dot(cls.rotation_x(roll))
        )

    @staticmethod
    def homogeneous(rotation, translation):
        """Construye una matriz de transformación homogénea."""

        transform = np.eye(4, dtype=float)
        transform[:3, :3] = rotation
        transform[:3, 3] = translation

        return transform

    def chain_data(self, q):
        """
        Calcula los orígenes, ejes y transformaciones de
        las cuatro articulaciones.
        """

        q = np.asarray(q, dtype=float).reshape(self.n)

        transform = np.eye(4, dtype=float)

        joint_origins = []
        joint_axes = []
        link_transforms = []

        for index in range(self.n):
            fixed_rotation = self.rotation_rpy(
                self.origin_rpy[index]
            )

            fixed_transform = self.homogeneous(
                fixed_rotation,
                self.origin_xyz[index],
            )

            pre_joint = transform.dot(fixed_transform)

            joint_origins.append(
                pre_joint[:3, 3].copy()
            )

            joint_axes.append(
                pre_joint[:3, :3].dot(
                    np.array([0.0, 0.0, 1.0])
                )
            )

            joint_rotation = self.homogeneous(
                self.rotation_z(q[index]),
                np.zeros(3, dtype=float),
            )

            transform = pre_joint.dot(joint_rotation)

            link_transforms.append(
                transform.copy()
            )

        return joint_origins, joint_axes, link_transforms

    def forward_kinematics(self, q):
        """
        Calcula las posiciones del robot y la posición
        cartesiana del efector final.
        """

        joint_origins, _, link_transforms = self.chain_data(q)

        base = np.zeros(3, dtype=float)
        shoulder = joint_origins[0]
        elbow = joint_origins[2]
        wrist = joint_origins[3]

        local_end_effector = np.array(
            [
                self.tool_offset[0],
                self.tool_offset[1],
                self.tool_offset[2],
                1.0,
            ],
            dtype=float,
        )

        end_homogeneous = link_transforms[3].dot(
            local_end_effector
        )

        end_effector = end_homogeneous[:3]

        robot_points = np.vstack(
            [
                base,
                shoulder,
                elbow,
                wrist,
                end_effector,
            ]
        )

        return robot_points, end_effector

    def center_of_mass_positions(self, q):
        """Calcula la posición 3D de cada centro de masa."""

        _, _, link_transforms = self.chain_data(q)

        positions = []

        for index in range(self.n):
            local_center = np.append(
                self.com_local[index],
                1.0,
            )

            world_center = link_transforms[index].dot(
                local_center
            )

            positions.append(
                world_center[:3]
            )

        return positions

    def mass_matrix(self, q):
        """
        Calcula la matriz de inercia M(q) utilizando
        los jacobianos lineales y angulares.
        """

        q = np.asarray(q, dtype=float).reshape(self.n)

        joint_origins, joint_axes, link_transforms = (
            self.chain_data(q)
        )

        com_positions = self.center_of_mass_positions(q)

        mass_matrix = np.zeros(
            (self.n, self.n),
            dtype=float,
        )

        for link_index in range(self.n):
            jacobian_linear = np.zeros(
                (3, self.n),
                dtype=float,
            )

            jacobian_angular = np.zeros(
                (3, self.n),
                dtype=float,
            )

            for joint_index in range(link_index + 1):
                axis = joint_axes[joint_index]
                origin = joint_origins[joint_index]

                jacobian_linear[:, joint_index] = np.cross(
                    axis,
                    com_positions[link_index] - origin,
                )

                jacobian_angular[:, joint_index] = axis

            link_rotation = (
                link_transforms[link_index][:3, :3]
            )

            inertia_rotation = self.rotation_rpy(
                self.inertia_rpy[link_index]
            )

            inertia_link = (
                inertia_rotation
                .dot(self.inertia_tensor[link_index])
                .dot(inertia_rotation.T)
            )

            inertia_world = (
                link_rotation
                .dot(inertia_link)
                .dot(link_rotation.T)
            )

            translational_part = (
                self.masses[link_index]
                * jacobian_linear.T.dot(jacobian_linear)
            )

            rotational_part = (
                jacobian_angular.T
                .dot(inertia_world)
                .dot(jacobian_angular)
            )

            mass_matrix += (
                translational_part + rotational_part
            )

        # Pequeña regularización numérica.
        mass_matrix += (
            1.0e-6 * np.eye(self.n)
        )

        # Garantiza simetría numérica.
        return 0.5 * (
            mass_matrix + mass_matrix.T
        )

    def potential_energy(self, q):
        """Calcula la energía potencial gravitatoria."""

        positions = self.center_of_mass_positions(q)

        energy = 0.0

        for index in range(self.n):
            energy += (
                self.masses[index]
                * self.gravity
                * positions[index][2]
            )

        return float(energy)

    def gravity_vector(self, q, step=1.0e-6):
        """
        Calcula G(q) mediante la derivada numérica
        de la energía potencial.
        """

        q = np.asarray(q, dtype=float).reshape(self.n)

        gravity_vector = np.zeros(
            self.n,
            dtype=float,
        )

        for index in range(self.n):
            q_plus = q.copy()
            q_minus = q.copy()

            q_plus[index] += step
            q_minus[index] -= step

            positive_energy = self.potential_energy(
                q_plus
            )

            negative_energy = self.potential_energy(
                q_minus
            )

            gravity_vector[index] = (
                positive_energy - negative_energy
            ) / (2.0 * step)

        return gravity_vector

    def coriolis_vector(self, q, dq, step=1.0e-5):
        """
        Calcula el vector C(q,dq)dq mediante los
        símbolos de Christoffel.
        """

        q = np.asarray(q, dtype=float).reshape(self.n)
        dq = np.asarray(dq, dtype=float).reshape(self.n)

        mass_derivatives = np.zeros(
            (self.n, self.n, self.n),
            dtype=float,
        )

        for coordinate in range(self.n):
            q_plus = q.copy()
            q_minus = q.copy()

            q_plus[coordinate] += step
            q_minus[coordinate] -= step

            mass_derivatives[:, :, coordinate] = (
                self.mass_matrix(q_plus)
                - self.mass_matrix(q_minus)
            ) / (2.0 * step)

        coriolis_vector = np.zeros(
            self.n,
            dtype=float,
        )

        for i in range(self.n):
            total = 0.0

            for j in range(self.n):
                for k in range(self.n):
                    christoffel = 0.5 * (
                        mass_derivatives[i, j, k]
                        + mass_derivatives[i, k, j]
                        - mass_derivatives[j, k, i]
                    )

                    total += (
                        christoffel
                        * dq[j]
                        * dq[k]
                    )

            coriolis_vector[i] = total

        return coriolis_vector

    def inverse_dynamics(self, q, dq, desired_ddq):
        """
        Calcula los torques requeridos mediante:

        tau = M(q)ddq + C(q,dq)dq + G(q) + Ddq
        """

        q = np.asarray(q, dtype=float).reshape(self.n)
        dq = np.asarray(dq, dtype=float).reshape(self.n)

        desired_ddq = np.asarray(
            desired_ddq,
            dtype=float,
        ).reshape(self.n)

        torque = (
            self.mass_matrix(q).dot(desired_ddq)
            + self.coriolis_vector(q, dq)
            + self.gravity_vector(q)
            + self.damping * dq
        )

        return np.clip(
            torque,
            -self.torque_limits,
            self.torque_limits,
        )

    def forward_dynamics(self, q, dq, torque):
        """
        Calcula las aceleraciones articulares mediante:

        ddq = inv(M)[tau - C - G - Ddq]
        """

        q = np.asarray(q, dtype=float).reshape(self.n)
        dq = np.asarray(dq, dtype=float).reshape(self.n)

        torque = np.asarray(
            torque,
            dtype=float,
        ).reshape(self.n)

        limited_torque = np.clip(
            torque,
            -self.torque_limits,
            self.torque_limits,
        )

        right_side = (
            limited_torque
            - self.coriolis_vector(q, dq)
            - self.gravity_vector(q)
            - self.damping * dq
        )

        acceleration = np.linalg.solve(
            self.mass_matrix(q),
            right_side,
        )

        return acceleration

    @staticmethod
    def wrap_angles(q):
        """Mantiene los ángulos dentro del intervalo [-pi, pi]."""

        q = np.asarray(q, dtype=float)

        return (
            (q + np.pi)
            % (2.0 * np.pi)
            - np.pi
        )


if __name__ == '__main__':
    model = UR5eFourDOFModel()

    test_q = np.array(
        [0.2, -0.6, 0.8, -0.3],
        dtype=float,
    )

    test_dq = np.array(
        [0.1, -0.2, 0.15, 0.05],
        dtype=float,
    )

    robot_points, end_effector = (
        model.forward_kinematics(test_q)
    )

    mass_matrix = model.mass_matrix(test_q)
    gravity_vector = model.gravity_vector(test_q)
    coriolis_vector = model.coriolis_vector(
        test_q,
        test_dq,
    )

    equilibrium_torque = model.inverse_dynamics(
        test_q,
        test_dq,
        np.zeros(4, dtype=float),
    )

    resulting_acceleration = model.forward_dynamics(
        test_q,
        test_dq,
        equilibrium_torque,
    )

    print('Puntos del robot:')
    print(robot_points)

    print('\nPosicion del efector final:')
    print(end_effector)

    print('\nMatriz de inercia M(q):')
    print(mass_matrix)

    print('\nVector gravitacional G(q):')
    print(gravity_vector)

    print('\nVector de Coriolis:')
    print(coriolis_vector)

    print('\nTorques de equilibrio:')
    print(equilibrium_torque)

    print('\nAceleracion resultante:')
    print(resulting_acceleration)
