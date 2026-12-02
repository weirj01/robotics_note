"""Sampled LP reachability timing for a smooth, synthetic joint path."""

import numpy as np
from scipy.optimize import linprog
from closed_chain_planning import quintic


def derivatives(s):
    return np.array([1.0, 0.7 * np.pi * np.cos(np.pi * s)]), np.array(
        [0.0, -0.7 * np.pi**2 * np.sin(np.pi * s)]
    )


def retime(s, vmax, amax, derivative_fn=derivatives):
    """Each LP uses z=[x_i,u_i]; K[i] stores feasible [xmin,xmax].

    x(s_i+d)=x_i+2*d*u_i. At each sampled d, each joint adds one
    velocity-square and two acceleration inequalities in these two variables.
    Endpoint speeds are both zero in this teaching implementation.
    """
    s, vmax, amax = map(np.asarray, (s, vmax, amax))
    if len(s) < 2 or np.any(np.diff(s) <= 0) or np.any(vmax <= 0) or np.any(amax <= 0):
        raise ValueError("increasing grid and positive limits required")
    N = len(s) - 1
    K = np.zeros((N + 1, 2))
    rows = []
    for i in range(N):
        ds = s[i + 1] - s[i]
        A = []
        b = []
        for f in [0, 0.5, 1]:
            qp, qpp = derivative_fn(s[i] + f * ds)
            d = f * ds
            for p, pp, v, a in zip(qp, qpp, vmax, amax):
                A.extend([[p * p, 2 * d * p * p], [pp, p + 2 * d * pp], [-pp, -p - 2 * d * pp]])
                b.extend([v * v, a, a])
        A.append([-1, -2 * ds])
        b.append(0)
        rows.append((np.array(A), np.array(b)))
    for i in range(N - 1, -1, -1):
        ds = s[i + 1] - s[i]
        A, b = rows[i]
        A = np.vstack([A, [1, 2 * ds], [-1, -2 * ds]])
        b = np.r_[b, K[i + 1, 1], -K[i + 1, 0]]
        for j, sign in [(0, 1), (1, -1)]:
            sol = linprog(
                [sign, 0], A_ub=A, b_ub=b, bounds=[(0, None), (None, None)], method="highs"
            )
            assert sol.success, sol.message
            K[i, j] = max(0, sol.x[0])
    x = np.zeros(N + 1)
    u = np.zeros(N)
    assert K[0, 0] < 1e-8
    for i in range(N):
        ds = s[i + 1] - s[i]
        A, b = rows[i]
        A = np.vstack([A, [1, 2 * ds], [-1, -2 * ds]])
        b = np.r_[b, K[i + 1, 1], -K[i + 1, 0]]
        sol = linprog([0, -1], A_ub=A, b_ub=b, bounds=[(x[i], x[i]), (None, None)], method="highs")
        assert sol.success, sol.message
        u[i] = sol.x[1]
        x[i + 1] = max(0, x[i] + 2 * ds * u[i])
    return x, u, K


def validate(s, x, u, vmax, amax, derivative_fn=derivatives, samples=31):
    Uv = Ua = 0.0
    for i, d in enumerate(np.diff(s)):
        for z in np.linspace(0, d, samples):
            p, pp = derivative_fn(s[i] + z)
            xx = max(0, x[i] + 2 * z * u[i])
            Uv = max(Uv, np.max(abs(p) * np.sqrt(xx) / vmax))
            Ua = max(Ua, np.max(abs(pp * xx + p * u[i]) / amax))
    return Uv, Ua


if __name__ == "__main__":
    s = np.linspace(0, 1, 81)
    vmax = np.array([1.0, 1.2])
    amax = np.array([2.0, 3.0])
    x, u, K = retime(s, vmax, amax)
    uv, ua = validate(s, x, u, vmax, amax)
    gamma = max(1, uv, np.sqrt(ua)) * 1.00001
    x /= gamma**2
    u /= gamma**2
    uv2, ua2 = validate(s, x, u, vmax, amax)
    assert uv2 <= 1 + 1e-9 and ua2 <= 1 + 1e-9
    T = np.sum(2 * np.diff(s) / (np.sqrt(x[:-1]) + np.sqrt(x[1:])))
    print("LP time", T, "raw utilization", uv, ua, "scaled", uv2, ua2)
    _, v, a = quintic(np.linspace(0, 2, 2001), 2)
    _, v2, a2 = quintic(np.linspace(0, 4, 2001), 4)
    assert np.allclose(v / 2, v2) and np.allclose(a / 4, a2)
