"""Small vector/quaternion helpers for the experimental rigid-body simulator."""
from __future__ import annotations

import math


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def matvec(matrix, v):
    return tuple(dot(row, v) for row in matrix)


def solve(matrix, vector):
    """Pivoted Gaussian elimination, rejecting singular allocations/inertia."""
    n = len(vector)
    a = [list(row) + [float(v)] for row, v in zip(matrix, vector)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda i: abs(a[i][col]))
        if abs(a[pivot][col]) < 1e-12:
            raise ValueError("singular matrix")
        a[col], a[pivot] = a[pivot], a[col]
        divisor = a[col][col]
        a[col] = [x / divisor for x in a[col]]
        for i in range(n):
            if i != col:
                factor = a[i][col]
                a[i] = [x - factor*y for x, y in zip(a[i], a[col])]
    return tuple(row[-1] for row in a)


def qmul(a, b):
    w,x,y,z = a
    s,u,v,t = b
    return (w*s-x*u-y*v-z*t, w*u+x*s+y*t-z*v,
            w*v-x*t+y*s+z*u, w*t+x*v-y*u+z*s)


def rotate(q, v):
    """Unit quaternion rotates body vector into world coordinates."""
    result = qmul(qmul(q, (0.0, *v)), (q[0], -q[1], -q[2], -q[3]))
    return result[1:]


def unrotate(q, v):
    return rotate((q[0], -q[1], -q[2], -q[3]), v)


def integrate_quaternion(q, omega, dt):
    """Exponential body-rate integration and normalization."""
    mag = math.sqrt(dot(omega, omega))
    if mag == 0:
        return q
    half = mag * dt / 2
    fac = math.sin(half) / mag
    out = qmul(q, (math.cos(half), *(x*fac for x in omega)))
    norm = math.sqrt(dot(out, out))
    return tuple(x/norm for x in out)


def euler(q):
    w,x,y,z = q
    roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
    pitch = math.asin(max(-1.0, min(1.0, 2*(w*y-z*x))))
    yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return roll,pitch,yaw
