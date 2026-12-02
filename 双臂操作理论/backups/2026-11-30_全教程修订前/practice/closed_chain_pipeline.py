"""Same-model search -> optional SQP -> constrained curve -> joint timing -> report.

The planar rod has pin grasps, one scalar closure, sampled obstacle checks.
Every geometric segment is evaluated through object interpolation + analytic IK.
Each segment stops at both ends; the joined joint trajectory is C2, not jerk continuous.
"""

from pathlib import Path
import json
import platform
import numpy as np
import scipy
from closed_chain_planning import (
    L,
    BAR,
    BL,
    BR,
    MARGIN,
    lift,
    pose,
    fk,
    chain,
    valid,
    distances,
    plan,
    shortcut,
    dense_path,
    optimize,
    quintic,
)


class PlanarSegment:
    def __init__(self, a, b):
        self.start = pose(a)
        self.delta = pose(b) - self.start
        self.delta[2] = (self.delta[2] + np.pi) % (2 * np.pi) - np.pi
        self.signs = np.sign(np.asarray(a)[[1, 3]])
        if 0 in self.signs or np.linalg.norm(self.at(1) - b) > 1e-6:
            raise ValueError("incompatible IK branch")

    def at(self, s):
        q = lift(self.start + s * self.delta, self.signs)
        if q is None:
            raise ValueError("unreachable point on object curve")
        return q

    def derivatives(self, s):
        """Return q, dq/ds, d2q/ds2 via implicit differentiation of planar IK."""
        q = self.at(s)
        theta = self.start[2] + s * self.delta[2]
        direction = np.array([np.cos(theta), np.sin(theta)])
        normal = np.array([-direction[1], direction[0]])
        qp, qpp = [], []
        for arm, base, side in [(q[:2], BL, -1), (q[2:], BR, 1)]:
            _, _, J = fk(arm, base)
            if np.linalg.cond(J) > 1e8:
                raise ValueError("IK derivative singularity")
            endpoint_d = self.delta[:2] + side * BAR / 2 * self.delta[2] * normal
            endpoint_dd = -side * BAR / 2 * self.delta[2] ** 2 * direction
            v = np.linalg.solve(J, endpoint_d)
            a, b = arm
            # dJ/ds * q': centripetal terms of the two serial links.
            convective = -L * (
                np.array([np.cos(a), np.sin(a)]) * v[0] ** 2
                + np.array([np.cos(a + b), np.sin(a + b)]) * sum(v) ** 2
            )
            acc = np.linalg.solve(J, endpoint_dd - convective)
            qp.extend(v)
            qpp.extend(acc)
        return q, np.asarray(qp), np.asarray(qpp)


def timed_segment(segment, vmax, amax, bound_samples=301, time_samples=1001):
    """Conservative quintic duration from sampled derivative envelopes, then verify."""
    derivatives = [segment.derivatives(s) for s in np.linspace(0, 1, bound_samples)]
    m1 = np.max(np.abs([row[1] for row in derivatives]), axis=0)
    m2 = np.max(np.abs([row[2] for row in derivatives]), axis=0)
    # max s_dot = 15/(8T); max |s_ddot| = 10/(sqrt(3)*T^2).
    T = 1.02 * max(
        0.05,
        np.max(1.875 * m1 / vmax),
        np.sqrt(np.max((1.875**2 * m2 + 10 / np.sqrt(3) * m1) / amax)),
    )
    for _ in range(4):
        t = np.linspace(0, T, time_samples)
        s, sd, sdd = quintic(t, T)
        values = [segment.derivatives(value) for value in s]
        q = np.array([row[0] for row in values])
        qp = np.array([row[1] for row in values])
        qpp = np.array([row[2] for row in values])
        qd = qp * sd[:, None]
        qdd = qpp * sd[:, None] ** 2 + qp * sdd[:, None]
        uv = float(np.max(np.abs(qd) / vmax))
        ua = float(np.max(np.abs(qdd) / amax))
        if uv <= 1 and ua <= 1:
            return t, q, qd, qdd
        T *= max(uv, np.sqrt(ua)) * 1.02
    raise ValueError("timing revalidation failed")


def compact_path(path):
    """Remove redundant waypoints only when the same constrained connector passes."""
    from closed_chain_planning import connect

    selected = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = min(i + 20, len(path) - 1)
        while j > i + 1 and connect(path[i], path[j]) is None:
            j -= 1
        if connect(path[i], path[j]) is None:
            raise ValueError("invalid input edge")
        selected.append(path[j])
        i = j
    return np.asarray(selected)


def run(output_dir=None, seed=42):
    a = lift(np.array([0.06283879, 0.44643266, 0.89104289]))
    b = lift(np.array([0.18920309, 0.34068931, -1.73061749]))
    raw, iterations = plan(a, b, seed=seed)
    if raw is None:
        raise RuntimeError("planning budget exhausted")
    shortened = shortcut(raw)
    nodes = compact_path(shortened)
    optimized, _, history = optimize(nodes, iters=5)
    if dense_path(optimized) is None:
        raise RuntimeError("optimizer output invalid")
    vmax = np.ones(4)  # rad/s, both arms together
    amax = np.ones(4) * 2  # rad/s^2
    arrays = [[], [], [], []]
    offset = 0.0
    for i, (qa, qb) in enumerate(zip(optimized[:-1], optimized[1:])):
        t, q, qd, qdd = timed_segment(PlanarSegment(qa, qb), vmax, amax)
        take = slice(None) if i == 0 else slice(1, None)
        arrays[0].extend(t[take] + offset)
        for target, value in zip(arrays[1:], [q, qd, qdd]):
            target.extend(value[take])
        offset += t[-1]
    t, q, qd, qdd = map(np.asarray, arrays)
    closure = float(max(abs(chain(value)[0]) for value in q))
    distance = float(min(np.min(distances(value)) for value in q))
    report = dict(
        model="planar_2R_pin_grasp",
        seed=seed,
        search_iterations=iterations,
        raw_nodes=len(raw),
        geometric_segments=len(optimized) - 1,
        trajectory_samples=len(t),
        duration_s=float(t[-1]),
        max_closure_m=closure,
        min_distance_m=distance,
        max_velocity_utilization=float(np.max(np.abs(qd) / vmax)),
        max_acceleration_utilization=float(np.max(np.abs(qdd) / amax)),
        optimization_cost=history,
        time_rule="stop_at_each_join_quintic",
        geometry="object_linear_translation_and_shortest_angle_then_fixed_branch_IK",
        validation="sampled_pass",
        samples_per_timed_segment=1001,
        continuous_collision_certified=False,
        torque_utilization=None,
        execution_feedback=None,
        environment=dict(
            python=platform.python_version(), numpy=np.__version__, scipy=scipy.__version__
        ),
    )
    assert all(valid(value) for value in q)
    assert closure < 1e-6 and distance >= MARGIN
    assert report["max_velocity_utilization"] <= 1
    assert report["max_acceleration_utilization"] <= 1
    assert np.linalg.norm(q[0] - a) < 1e-8 and np.linalg.norm(q[-1] - b) < 1e-8
    assert np.max(np.abs(qd[[0, -1]])) < 1e-8
    assert np.max(np.abs(qdd[[0, -1]])) < 1e-8
    if output_dir is not None:
        output_dir = Path(output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)
        np.savez(
            output_dir / "03_closed_chain_pipeline.npz",
            raw=raw,
            optimized=optimized,
            t=t,
            q=q,
            qd=qd,
            qdd=qdd,
            vmax=vmax,
            amax=amax,
        )
        (output_dir / "03_closed_chain_pipeline.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n"
        )
    return report


if __name__ == "__main__":
    result = run(Path(__file__).resolve().parent / "results")
    print(json.dumps(result, ensure_ascii=False, indent=2))
