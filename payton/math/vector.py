import numpy as np

Vector3D = list[float]
Vector2D = list[float]


def vector_length(v: np.ndarray) -> float:
    """Return the Euclidean length of a NumPy vector.

    Parameters
    ----------
    v : numpy.ndarray
        Vector to measure.

    Returns
    -------
    float
        Length of the vector.
    """
    return float(np.sqrt(np.sum(v**2, axis=-1)))


def normalize_vector_np(v: np.ndarray) -> np.ndarray:
    """Normalize a NumPy vector to unit length.

    Parameters
    ----------
    v : numpy.ndarray
        Vector to normalize.

    Returns
    -------
    numpy.ndarray
        Unit-length vector. Zero-length inputs produce NaNs, matching
        NumPy division semantics.
    """
    return (v.T / np.sqrt(np.sum(v**2, axis=-1))).T
