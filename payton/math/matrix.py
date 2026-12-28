from typing import Any

import numpy as np

from payton.math.vector import Vector3D, normalize_vector_np

DIFF = 0.0000001

Matrix = list[Vector3D]

IDENTITY_MATRIX: Matrix = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
]

NP_IDENTITY_MATRIX = np.array(IDENTITY_MATRIX, dtype=np.float32)


def matrix_to_position_and_quaternion(
    matrix: np.ndarray | list[Vector3D],
) -> tuple[list[float], tuple[float, float, float, float]]:
    """Convert a 4x4 transformation matrix to position and quaternion.

    Args:
        matrix (list of list): A 4x4 transformation matrix.

    Returns:
        tuple: (position, quaternion)
    """
    # Ensure the input is in the form of a numpy array
    mat: np.ndarray = np.array(matrix, dtype=np.float32)

    # Extract the position (translation) part
    position = mat[3, :3]

    # Extract the rotation part
    rotation_matrix = mat[:3, :3]
    rotation_matrix = rotation_matrix.T

    # Calculate quaternion components
    trace = rotation_matrix[0, 0] + rotation_matrix[1, 1] + rotation_matrix[2, 2]

    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (rotation_matrix[2, 1] - rotation_matrix[1, 2]) * s
        y = (rotation_matrix[0, 2] - rotation_matrix[2, 0]) * s
        z = (rotation_matrix[1, 0] - rotation_matrix[0, 1]) * s
    else:
        if (
            rotation_matrix[0, 0] > rotation_matrix[1, 1]
            and rotation_matrix[0, 0] > rotation_matrix[2, 2]
        ):
            s = 2.0 * np.sqrt(
                1.0
                + rotation_matrix[0, 0]
                - rotation_matrix[1, 1]
                - rotation_matrix[2, 2]
            )
            w = (rotation_matrix[2, 1] - rotation_matrix[1, 2]) / s
            x = 0.25 * s
            y = (rotation_matrix[0, 1] + rotation_matrix[1, 0]) / s
            z = (rotation_matrix[0, 2] + rotation_matrix[2, 0]) / s
        elif rotation_matrix[1, 1] > rotation_matrix[2, 2]:
            s = 2.0 * np.sqrt(
                1.0
                + rotation_matrix[1, 1]
                - rotation_matrix[0, 0]
                - rotation_matrix[2, 2]
            )
            w = (rotation_matrix[0, 2] - rotation_matrix[2, 0]) / s
            x = (rotation_matrix[0, 1] + rotation_matrix[1, 0]) / s
            y = 0.25 * s
            z = (rotation_matrix[1, 2] + rotation_matrix[2, 1]) / s
        else:
            s = 2.0 * np.sqrt(
                1.0
                + rotation_matrix[2, 2]
                - rotation_matrix[0, 0]
                - rotation_matrix[1, 1]
            )
            w = (rotation_matrix[1, 0] - rotation_matrix[0, 1]) / s
            x = (rotation_matrix[0, 2] + rotation_matrix[2, 0]) / s
            y = (rotation_matrix[1, 2] + rotation_matrix[2, 1]) / s
            z = 0.25 * s

    quaternion = (x, y, z, w)

    return position.tolist(), quaternion  # type: ignore


def matrix_inverse(matrix: np.ndarray) -> np.ndarray:
    """Return the inverse of a square matrix.

    Parameters
    ----------
    matrix : numpy.ndarray
        Matrix to invert.

    Returns
    -------
    numpy.ndarray
        Inverse of the matrix.
    """
    return np.linalg.inv(matrix)


def apply_matrix_to_vector(
    matrix: np.ndarray, vector: np.ndarray | Vector3D
) -> np.ndarray:
    """Apply a matrix to a 3- or 4-component row vector.

    Parameters
    ----------
    matrix : numpy.ndarray
        Transformation matrix.
    vector : numpy.ndarray or Vector3D
        Vector to transform. A 3-component vector is treated as a point and
        converted to homogeneous coordinates before multiplication.

    Returns
    -------
    numpy.ndarray
        Transformed vector.
    """
    vec = np.asarray(vector)
    if vec.size == 3:
        vec4 = np.array([vec[0], vec[1], vec[2], 1.0], dtype=vec.dtype)
        vec4 = np.dot(vec4, matrix)
        if np.allclose(vec4[3], 0.0):
            vec4[:] = [np.inf, np.inf, np.inf, np.inf]
        else:
            vec4 /= vec4[3]
        return vec4[:3]
    if vec.size == 4:
        return np.dot(vec, matrix)
    raise ValueError("Vector size unsupported")


def create_perspective_projection_from_bounds(
    left: float,
    right: float,
    bottom: float,
    top: float,
    near: float,
    far: float,
    dtype: Any = None,
) -> np.ndarray:
    """Create a perspective projection matrix from near-plane bounds.

    Parameters
    ----------
    left : float
        Left bound of the near plane.
    right : float
        Right bound of the near plane.
    bottom : float
        Bottom bound of the near plane.
    top : float
        Top bound of the near plane.
    near : float
        Distance to the near clipping plane.
    far : float
        Distance to the far clipping plane.
    dtype : optional
        NumPy dtype for the resulting matrix.

    Returns
    -------
    numpy.ndarray
        A 4x4 perspective projection matrix.
    """
    a = (right + left) / (right - left)
    b = (top + bottom) / (top - bottom)
    c = -(far + near) / (far - near)
    d = -2.0 * far * near / (far - near)
    e = 2.0 * near / (right - left)
    f = 2.0 * near / (top - bottom)

    return np.array(
        (
            (e, 0.0, 0.0, 0.0),
            (0.0, f, 0.0, 0.0),
            (a, b, c, -1.0),
            (0.0, 0.0, d, 0.0),
        ),
        dtype=dtype,
    )


def create_perspective_projection(
    fov: float,
    aspect: float,
    near: float,
    far: float,
    dtype: Any = None,
) -> np.ndarray:
    """Create a perspective projection matrix.

    Parameters
    ----------
    fov : float
        Vertical field of view in degrees.
    aspect : float
        Viewport aspect ratio (width / height).
    near : float
        Distance to the near clipping plane.
    far : float
        Distance to the far clipping plane.
    dtype : optional
        NumPy dtype for the resulting matrix.

    Returns
    -------
    numpy.ndarray
        A 4x4 perspective projection matrix.
    """
    ymax = near * np.tan(fov * np.pi / 360.0)
    xmax = ymax * aspect
    return create_perspective_projection_from_bounds(
        -xmax, xmax, -ymax, ymax, near, far, dtype=dtype
    )


create_perspective_projection_matrix = create_perspective_projection


def create_orthogonal_projection(
    left: float,
    right: float,
    bottom: float,
    top: float,
    near: float,
    far: float,
    dtype: Any = None,
) -> np.ndarray:
    """Create an orthographic projection matrix.

    Parameters
    ----------
    left : float
        Left bound of the near plane.
    right : float
        Right bound of the near plane.
    bottom : float
        Bottom bound of the near plane.
    top : float
        Top bound of the near plane.
    near : float
        Distance to the near clipping plane.
    far : float
        Distance to the far clipping plane.
    dtype : optional
        NumPy dtype for the resulting matrix.

    Returns
    -------
    numpy.ndarray
        A 4x4 orthographic projection matrix.
    """
    rml = right - left
    tmb = top - bottom
    fmn = far - near

    a = 2.0 / rml
    b = 2.0 / tmb
    c = -2.0 / fmn
    tx = -(right + left) / rml
    ty = -(top + bottom) / tmb
    tz = -(far + near) / fmn

    return np.array(
        (
            (a, 0.0, 0.0, 0.0),
            (0.0, b, 0.0, 0.0),
            (0.0, 0.0, c, 0.0),
            (tx, ty, tz, 1.0),
        ),
        dtype=dtype,
    )


create_orthogonal_projection_matrix = create_orthogonal_projection


def create_look_at(
    eye: np.ndarray | Vector3D,
    target: np.ndarray | Vector3D,
    up: np.ndarray | Vector3D,
    dtype: Any = None,
) -> np.ndarray:
    """Create a look-at view matrix.

    Parameters
    ----------
    eye : numpy.ndarray or Vector3D
        Position of the camera in world coordinates.
    target : numpy.ndarray or Vector3D
        Point in world coordinates the camera is looking at.
    up : numpy.ndarray or Vector3D
        Up direction of the camera.
    dtype : optional
        NumPy dtype for the resulting matrix.

    Returns
    -------
    numpy.ndarray
        A 4x4 view matrix.
    """
    eye_arr = np.asarray(eye)
    target_arr = np.asarray(target)
    up_arr = np.asarray(up)

    forward = normalize_vector_np(target_arr - eye_arr)
    side = normalize_vector_np(np.cross(forward, up_arr))
    up_arr = normalize_vector_np(np.cross(side, forward))

    return np.array(
        (
            (side[0], up_arr[0], -forward[0], 0.0),
            (side[1], up_arr[1], -forward[1], 0.0),
            (side[2], up_arr[2], -forward[2], 0.0),
            (
                -np.dot(side, eye_arr),
                -np.dot(up_arr, eye_arr),
                np.dot(forward, eye_arr),
                1.0,
            ),
        ),
        dtype=dtype,
    )
