import math
from typing import Iterable, Sequence

import numpy as np


def normalize_quaternion(quaternion_xyzw: Sequence[float]) -> np.ndarray:
    quaternion = np.asarray(quaternion_xyzw, dtype=float)
    norm = np.linalg.norm(quaternion)
    if norm < 1e-12:
        raise ValueError("Quaternion norm is zero.")
    return quaternion / norm


def quaternion_to_rotation_matrix(quaternion_xyzw: Sequence[float]) -> np.ndarray:
    x, y, z, w = normalize_quaternion(quaternion_xyzw)

    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z

    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=float,
    )


def rotation_matrix_to_quaternion(rotation_matrix: Sequence[Sequence[float]]) -> np.ndarray:
    r = np.asarray(rotation_matrix, dtype=float)
    trace = np.trace(r)

    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s

    return normalize_quaternion([x, y, z, w])


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    w = cr * cp * cy + sr * sp * sy
    return normalize_quaternion([x, y, z, w])


def pose_to_matrix(
    position: Sequence[float],
    quaternion_xyzw: Sequence[float],
) -> np.ndarray:
    transform = np.eye(4, dtype=float)
    transform[:3, :3] = quaternion_to_rotation_matrix(quaternion_xyzw)
    transform[:3, 3] = np.asarray(position, dtype=float)
    return transform


def matrix_to_pose(transform: Sequence[Sequence[float]]) -> tuple[np.ndarray, np.ndarray]:
    transform_array = np.asarray(transform, dtype=float)
    if transform_array.shape != (4, 4):
        raise ValueError("Transform matrix must be 4x4.")

    position = transform_array[:3, 3].copy()
    quaternion_xyzw = rotation_matrix_to_quaternion(transform_array[:3, :3])
    return position, quaternion_xyzw


def invert_transform(transform: Sequence[Sequence[float]]) -> np.ndarray:
    transform_array = np.asarray(transform, dtype=float)
    if transform_array.shape != (4, 4):
        raise ValueError("Transform matrix must be 4x4.")
    return np.linalg.inv(transform_array)


def compose_transforms(*transforms: Iterable[Sequence[Sequence[float]]]) -> np.ndarray:
    if not transforms:
        raise ValueError("At least one transform is required.")

    result = np.eye(4, dtype=float)
    for transform in transforms:
        transform_array = np.asarray(transform, dtype=float)
        if transform_array.shape != (4, 4):
            raise ValueError("Each transform matrix must be 4x4.")
        result = result @ transform_array
    return result
