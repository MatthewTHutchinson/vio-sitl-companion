"""Hamilton WXYZ quaternion operations shared by input and output adapters.

rotate(q, v) expresses a vector in q's destination frame. OpenVINS JPL-to-Hamilton
conversion remains explicit in the state adapter; these primitives do not infer it.
"""

from collections.abc import Sequence


def quat_mul(a: Sequence[float], b: Sequence[float]) -> list[float]:
    w, x, y, z = a
    s, i, j, k = b
    return [
        w * s - x * i - y * j - z * k,
        w * i + x * s + y * k - z * j,
        w * j - x * k + y * s + z * i,
        w * k + x * j - y * i + z * s,
    ]


def conj(q: Sequence[float]) -> list[float]:
    return [q[0], -q[1], -q[2], -q[3]]


def rotate(q: Sequence[float], v: Sequence[float]) -> list[float]:
    return quat_mul(quat_mul(q, [0, *v]), conj(q))[1:]
