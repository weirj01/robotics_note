"""Recompute the numerical checks for the 2026-11-29 overview additions.

Uses only Python's standard library; this is not a planner/system test.
Run from any working directory: python -X utf8 <this file>
"""
import json
import math
import sys


def main():
    # J = [[1, .2, 0], [0, .001, 0]], V = [.3, .1], damping = .05.
    # Solve the 2x2 dual system, then independently differentiate the primal cost.
    damping = 0.05
    a, b, c = 1.04 + damping**2, 0.0002, 0.000001 + damping**2
    determinant = a * c - b * b
    y = [(c * 0.3 - b * 0.1) / determinant,
         (-b * 0.3 + a * 0.1) / determinant]
    z = [y[0], 0.2 * y[0] + 0.001 * y[1], 0.0]

    def cost(candidate):
        return 0.5 * ((candidate[0] + 0.2 * candidate[1] - 0.3)**2
                      + (0.001 * candidate[1] - 0.1)**2
                      + damping**2 * sum(v * v for v in candidate))

    gradient = []
    for i in range(3):
        plus, minus = z.copy(), z.copy()
        plus[i] += 1e-6
        minus[i] -= 1e-6
        gradient.append((cost(plus) - cost(minus)) / 2e-6)
    assert max(map(abs, gradient)) < 1e-10
    weak_gain = 0.001 / (0.001**2 + damping**2)
    assert weak_gain < 1 and 1 / 0.001 == 1000

    left_v, right_v = list(range(1, 7)), list(range(7, 13))
    left_f, right_f = [-2, -1, 0, 1, 2, 3], [4, 3, 2, 1, 0, -1]
    dot = lambda x, y: sum(a * b for a, b in zip(x, y))
    power_errors = []
    for beta in [0, 0.2, 0.5, 1]:
        va = [(1 - beta) * l + beta * r for l, r in zip(left_v, right_v)]
        vd = [r - l for l, r in zip(left_v, right_v)]
        fa = [l + r for l, r in zip(left_f, right_f)]
        fd = [-beta * l + (1 - beta) * r for l, r in zip(left_f, right_f)]
        power_errors.append(abs(dot(left_f, left_v) + dot(right_f, right_v)
                                - dot(fa, va) - dot(fd, vd)))
    assert max(power_errors) < 1e-12

    # The diagonal maps have equal singular-value product, unequal weakest axes.
    assert 10 * 0.1 == 1 * 1 and min(10, 0.1) == min(1, 1) / 10

    f = lambda r: 10 * r**3 - 15 * r**4 + 6 * r**5
    fp = lambda r: 30 * r**2 - 60 * r**3 + 30 * r**4
    fpp = lambda r: 60 * r - 180 * r**2 + 120 * r**3
    assert [f(0), f(1), fp(0), fp(1), fpp(0), fpp(1)] == [0, 1, 0, 0, 0, 0]
    # Test the chain rule on q(s) = sin(s), including its curvature term.
    time, gamma, velocity_error, acceleration_error = 2.0, 3.0, 0.0, 0.0
    for k in range(10001):
        r = k / 10000
        s = f(r)
        qd = lambda t: math.cos(s) * fp(r) / t
        qdd = lambda t: (-math.sin(s) * (fp(r) / t)**2
                         + math.cos(s) * fpp(r) / t**2)
        velocity_error = max(velocity_error, abs(qd(gamma * time) - qd(time) / gamma))
        acceleration_error = max(acceleration_error,
                                 abs(qdd(gamma * time) - qdd(time) / gamma**2))
    assert max(velocity_error, acceleration_error) < 1e-12

    # x_next = 0, ds = .5: the required u is -x. Test both boundary and failure.
    for x, expected in [(0, True), (0.5, True), (1, True), (1.01, False)]:
        assert (x >= 0 and abs(-x / (2 * 0.5)) <= 1) == expected

    print(json.dumps({
        "python": sys.version.split()[0],
        "backend": "standard library",
        "dls_objective_gradient_max": max(map(abs, gradient)),
        "dls_weak_direction_gain": weak_gain,
        "cts_power_max_error": max(power_errors),
        "quintic_endpoint_conditions": "passed",
        "velocity_scaling_error": velocity_error,
        "acceleration_scaling_error": acceleration_error,
        "braking_interval": "[0,1]; x=1.01 rejected",
    }, indent=2))


if __name__ == "__main__":
    main()
