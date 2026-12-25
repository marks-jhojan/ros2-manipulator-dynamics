import math
from typing import Iterable

import numpy as np


DOF = 4


def _vector4(values: Iterable[float], name: str) -> np.ndarray:
    vector = np.asarray(list(values), dtype=float)

    if vector.shape != (DOF,):
        raise ValueError(
            f'{name} debe contener exactamente {DOF} valores.'
        )

    return vector


def forward_kinematics(joint_positions, lengths) -> np.ndarray:
    """
    Calcula los puntos del manipulador serial 4R.

    Configuración:
        q1: giro de la base alrededor de z.
        q2: elevación del hombro.
        q3: flexión del codo.
        q4: flexión de la muñeca.

    lengths:
        [altura_base, brazo, antebrazo, muñeca]
    """

    q = _vector4(joint_positions, 'joint_positions')
    l = _vector4(lengths, 'lengths')

    q1, q2, q3, q4 = q
    base_height, link_2, link_3, link_4 = l

    shoulder = np.array(
        [0.0, 0.0, base_height],
        dtype=float
    )

    angle_2 = q2
    angle_3 = q2 + q3
    angle_4 = q2 + q3 + q4

    radial_elbow = link_2 * math.cos(angle_2)
    z_elbow = base_height + link_2 * math.sin(angle_2)

    radial_wrist = (
        radial_elbow
        + link_3 * math.cos(angle_3)
    )
    z_wrist = (
        z_elbow
        + link_3 * math.sin(angle_3)
    )

    radial_tool = (
        radial_wrist
        + link_4 * math.cos(angle_4)
    )
    z_tool = (
        z_wrist
        + link_4 * math.sin(angle_4)
    )

    cos_q1 = math.cos(q1)
    sin_q1 = math.sin(q1)

    elbow = np.array(
        [
            radial_elbow * cos_q1,
            radial_elbow * sin_q1,
            z_elbow
        ],
        dtype=float
    )

    wrist = np.array(
        [
            radial_wrist * cos_q1,
            radial_wrist * sin_q1,
            z_wrist
        ],
        dtype=float
    )

    tool = np.array(
        [
            radial_tool * cos_q1,
            radial_tool * sin_q1,
            z_tool
        ],
        dtype=float
    )

    return np.vstack([
        np.array([0.0, 0.0, 0.0], dtype=float),
        shoulder,
        elbow,
        wrist,
        tool
    ])


def inertia_matrix(
    joint_positions,
    masses,
    lengths,
    inertias
) -> np.ndarray:
    """
    Matriz de inercia equivalente simplificada.

    Se utiliza una matriz diagonal cuya magnitud cambia
    moderadamente con la configuración articular.
    """

    q = _vector4(joint_positions, 'joint_positions')
    m = _vector4(masses, 'masses')
    l = _vector4(lengths, 'lengths')
    inertia = _vector4(inertias, 'inertias')

    _, link_2, link_3, link_4 = l
    _, q2, q3, q4 = q

    j1 = (
        inertia[0]
        + m[1] * (0.5 * link_2) ** 2
        + m[2] * (link_2 + 0.5 * link_3) ** 2
        + m[3] * (
            link_2 + link_3 + 0.5 * link_4
        ) ** 2
    )

    j2 = (
        inertia[1]
        + 0.25 * m[1] * link_2 ** 2
        + m[2] * (
            link_2 ** 2
            + 0.25 * link_3 ** 2
        )
        + m[3] * (
            link_2 ** 2
            + link_3 ** 2
            + 0.25 * link_4 ** 2
        )
    )

    j3 = (
        inertia[2]
        + 0.25 * m[2] * link_3 ** 2
        + m[3] * (
            link_3 ** 2
            + 0.25 * link_4 ** 2
        )
    )

    j4 = (
        inertia[3]
        + 0.25 * m[3] * link_4 ** 2
    )

    # Dependencia moderada con la configuración.
    j1 *= 1.0 + 0.08 * math.cos(q2) ** 2
    j2 *= 1.0 + 0.10 * math.cos(q3)
    j3 *= 1.0 + 0.08 * math.cos(q4)

    diagonal = np.maximum(
        np.array([j1, j2, j3, j4]),
        1e-4
    )

    return np.diag(diagonal)


def gravity_vector(
    joint_positions,
    masses,
    lengths,
    gravity: float
) -> np.ndarray:
    """Calcula el vector gravitacional aproximado."""

    q = _vector4(joint_positions, 'joint_positions')
    m = _vector4(masses, 'masses')
    l = _vector4(lengths, 'lengths')

    _, q2, q3, q4 = q
    _, link_2, link_3, link_4 = l

    angle_2 = q2
    angle_3 = q2 + q3
    angle_4 = q2 + q3 + q4

    gravity_torque_2 = gravity * (
        (
            m[1] * link_2 / 2.0
            + m[2] * link_2
            + m[3] * link_2
        ) * math.cos(angle_2)
        + (
            m[2] * link_3 / 2.0
            + m[3] * link_3
        ) * math.cos(angle_3)
        + (
            m[3] * link_4 / 2.0
        ) * math.cos(angle_4)
    )

    gravity_torque_3 = gravity * (
        (
            m[2] * link_3 / 2.0
            + m[3] * link_3
        ) * math.cos(angle_3)
        + (
            m[3] * link_4 / 2.0
        ) * math.cos(angle_4)
    )

    gravity_torque_4 = (
        gravity
        * m[3]
        * link_4
        / 2.0
        * math.cos(angle_4)
    )

    return np.array([
        0.0,
        gravity_torque_2,
        gravity_torque_3,
        gravity_torque_4
    ], dtype=float)


def coriolis_vector(
    joint_positions,
    joint_velocities
) -> np.ndarray:
    """
    Términos centrífugos y de Coriolis simplificados.
    """

    q = _vector4(joint_positions, 'joint_positions')
    dq = _vector4(
        joint_velocities,
        'joint_velocities'
    )

    _, _, q3, q4 = q
    dq1, dq2, dq3, dq4 = dq

    coupling_23 = 0.020 * math.sin(q3)
    coupling_34 = 0.012 * math.sin(q4)

    c1 = 0.035 * dq1 * abs(dq1)

    c2 = (
        0.030 * dq2 * abs(dq2)
        + coupling_23 * (
            2.0 * dq2 * dq3
            + dq3 ** 2
        )
    )

    c3 = (
        0.025 * dq3 * abs(dq3)
        - coupling_23 * dq2 ** 2
        + coupling_34 * (
            2.0 * dq3 * dq4
            + dq4 ** 2
        )
    )

    c4 = (
        0.018 * dq4 * abs(dq4)
        - coupling_34 * dq3 ** 2
    )

    return np.array(
        [c1, c2, c3, c4],
        dtype=float
    )


def damping_vector(
    joint_velocities,
    damping
) -> np.ndarray:
    dq = _vector4(
        joint_velocities,
        'joint_velocities'
    )
    b = _vector4(damping, 'damping')

    return b * dq


def direct_dynamics(
    joint_positions,
    joint_velocities,
    torques,
    masses,
    lengths,
    inertias,
    damping,
    gravity: float
) -> np.ndarray:
    """
    Dinámica directa:

    qdd = M(q)^-1 [tau - C(q,dq) - G(q) - B dq]
    """

    q = _vector4(joint_positions, 'joint_positions')
    dq = _vector4(
        joint_velocities,
        'joint_velocities'
    )
    tau = _vector4(torques, 'torques')

    mass_matrix = inertia_matrix(
        q,
        masses,
        lengths,
        inertias
    )

    coriolis = coriolis_vector(q, dq)

    gravity_torque = gravity_vector(
        q,
        masses,
        lengths,
        gravity
    )

    damping_torque = damping_vector(
        dq,
        damping
    )

    generalized_force = (
        tau
        - coriolis
        - gravity_torque
        - damping_torque
    )

    return np.linalg.solve(
        mass_matrix,
        generalized_force
    )


def inverse_dynamics_control(
    joint_positions,
    joint_velocities,
    desired_positions,
    desired_velocities,
    desired_accelerations,
    masses,
    lengths,
    inertias,
    damping,
    gravity: float,
    kp,
    kd
) -> np.ndarray:
    """
    Dinámica inversa con compensación del modelo y
    realimentación PD.
    """

    q = _vector4(joint_positions, 'joint_positions')
    dq = _vector4(
        joint_velocities,
        'joint_velocities'
    )

    q_desired = _vector4(
        desired_positions,
        'desired_positions'
    )
    dq_desired = _vector4(
        desired_velocities,
        'desired_velocities'
    )
    ddq_desired = _vector4(
        desired_accelerations,
        'desired_accelerations'
    )

    kp_vector = _vector4(kp, 'kp')
    kd_vector = _vector4(kd, 'kd')

    position_error = q_desired - q
    velocity_error = dq_desired - dq

    commanded_acceleration = (
        ddq_desired
        + kp_vector * position_error
        + kd_vector * velocity_error
    )

    mass_matrix = inertia_matrix(
        q,
        masses,
        lengths,
        inertias
    )

    coriolis = coriolis_vector(q, dq)

    gravity_torque = gravity_vector(
        q,
        masses,
        lengths,
        gravity
    )

    damping_torque = damping_vector(
        dq,
        damping
    )

    return (
        mass_matrix @ commanded_acceleration
        + coriolis
        + gravity_torque
        + damping_torque
    )