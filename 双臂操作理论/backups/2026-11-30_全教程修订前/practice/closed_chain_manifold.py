"""Teaching algorithms on regular equality manifolds; finite-sample validity only."""

import numpy as np


def tangent_basis(J, rtol=1e-8):
    _, s, v = np.linalg.svd(J, full_matrices=True)
    r = np.sum(s > rtol * s[0]) if len(s) else 0
    return v[r:].T, r


def project(q, phi, jac, tol=1e-10, max_iter=40, limit=0.3):
    q = np.array(q, dtype=float)
    start = q.copy()
    for k in range(max_iter + 1):
        e = np.asarray(phi(q))
        J = jac(q)
        if np.linalg.norm(e) < tol:
            return q, dict(success=True, iterations=k, correction=np.linalg.norm(q - start))
        if k == max_iter or np.linalg.matrix_rank(J) < len(e):
            break
        d = -np.linalg.pinv(J) @ e
        d *= min(1, limit / max(np.linalg.norm(d), 1e-15))
        for a in [1, 0.5, 0.25, 0.125, 0.0625]:
            if np.linalg.norm(phi(q + a * d)) < np.linalg.norm(e):
                q = q + a * d
                break
        else:
            break
    return None, dict(success=False, iterations=k)


def project_candidate(raw, phi, jac, valid, correction_max):
    q, info = project(raw, phi, jac)
    return q if q is not None and info["correction"] <= correction_max and valid(q) else None


def projection_sample(sample_uniform, project_fn, state_valid, max_trials=100):
    """Retrying sampler, identical to the chapter 3.2 interface."""
    for _ in range(max_trials):
        candidate = project_fn(sample_uniform())
        if candidate is not None and state_valid(candidate):
            return candidate
    return None


def tangent_sample(q, jac, radius, rng):
    """Return a first-order candidate, including the zero-dimensional case."""
    Z, _ = tangent_basis(jac(q))
    dim = Z.shape[1]
    if dim == 0:
        return np.asarray(q).copy()
    d = rng.normal(size=dim)
    while np.linalg.norm(d) == 0:
        d = rng.normal(size=dim)
    return q + Z @ (d / np.linalg.norm(d) * radius * rng.random() ** (1 / dim))


def constrained_step(
    q,
    target,
    jacobian_fn,
    project_fn,
    state_valid,
    local_connector,
    h=0.1,
    expected_rank=1,
    max_ratio=0.5,
    min_progress=1e-6,
):
    Z, rank = tangent_basis(jacobian_fn(q))
    if rank != expected_rank:
        return None, "rank_deficiency"
    d = Z @ (Z.T @ (target - q))
    n = np.linalg.norm(d)
    if n < min_progress:
        return None, "no_tangent_direction"
    dq = d * min(1, h / n)
    trial = q + dq
    new = project_fn(trial)
    if new is None:
        return None, "projection_failure"
    if np.linalg.norm(new - trial) > max_ratio * np.linalg.norm(dq):
        return None, "excessive_correction"
    if np.linalg.norm(target - q) - np.linalg.norm(target - new) < min_progress:
        return None, "no_progress"
    if not state_valid(new):
        return None, "invalid_state"
    edge = local_connector(q, new)
    return (edge, "advanced") if edge is not None else (None, "invalid_edge")


def chart_inverse(center, Z, u, phi, jac):
    q = center + Z @ u
    for k in range(30):
        e = np.r_[phi(q), Z.T @ (q - center) - u]
        if np.linalg.norm(e) < 1e-10:
            return q, k
        J = np.vstack([jac(q), Z.T])
        q -= np.linalg.solve(J, e)
    raise ValueError("chart inverse failed")


def circle_phi(q):
    return np.array([q @ q - 1])


def circle_jac(q):
    return np.array([2 * q])


def circle_connect(a, b, obstacle=None, h=0.03):
    th = np.arctan2(a[1], a[0])
    end = np.arctan2(b[1], b[0])
    d = (end - th + np.pi) % (2 * np.pi) - np.pi
    t = np.linspace(th, th + d, max(2, int(np.ceil(abs(d) / h)) + 1))
    p = np.column_stack([np.cos(t), np.sin(t)])
    return p if obstacle is None or all(not obstacle(x) for x in p) else None


def chart_walk(lazy=False, h=0.08, n=20, radius=0.35, eps=0.025):
    center = np.array([1.0, 0.0])
    Z = np.array([[0.0], [1.0]])
    u = 0.0
    path = [center]
    calls = 0
    charts = 1
    for i in range(n):
        u += h
        pred = center + Z[:, 0] * u
        if not lazy or abs(u) >= radius or abs(np.linalg.norm(pred) - 1) > eps or i == n - 1:
            q, _ = chart_inverse(center, Z, np.array([u]), circle_phi, circle_jac)
            calls += 1
        else:
            q = pred
        path.append(q)
        if abs(u) >= radius or (lazy and abs(np.linalg.norm(pred) - 1) > eps):
            center = q
            Z = np.array([[-q[1]], [q[0]]])
            u = 0.0
            charts += 1
    # Reconstruct every candidate to feasible circle. Count additional projections.
    reconstruction = 0
    out = []
    for q in path:
        if abs(circle_phi(q)[0]) > 1e-10:
            q, _ = project(q, circle_phi, circle_jac)
            reconstruction += 1
        out.append(q)
    return np.array(out), calls, reconstruction, charts


if __name__ == "__main__":
    q, info = project([1.4, 0.4], circle_phi, circle_jac)
    assert abs(circle_phi(q)[0]) < 1e-10
    Z, _ = tangent_basis(circle_jac(q))
    assert np.linalg.norm(circle_jac(q) @ Z) < 1e-12
    for lazy in [False, True]:
        p, a, b, c = chart_walk(lazy)
        assert max(abs(circle_phi(q)[0]) for q in p) < 1e-9
        print("lazy", lazy, "traversal corrections", a, "reconstruction", b, "charts", c)
    assert circle_connect([1, 0], [0, 1]) is not None
    assert circle_connect([1, 0], [0, 1], lambda p: 0.5 < p[0] < 0.8 and p[1] > 0.5) is None
    edge, status = constrained_step(
        np.array([1.0, 0.0]),
        np.array([0.0, 1.0]),
        circle_jac,
        lambda p: project(p, circle_phi, circle_jac)[0],
        lambda p: abs(circle_phi(p)[0]) < 1e-9,
        circle_connect,
    )
    assert status == "advanced" and edge is not None
    edge, status = constrained_step(
        np.array([1.0, 0.0]),
        np.array([-1.0, 0.0]),
        circle_jac,
        lambda p: project(p, circle_phi, circle_jac)[0],
        lambda p: abs(circle_phi(p)[0]) < 1e-9,
        circle_connect,
    )
    assert status == "no_tangent_direction"
    print("constrained step and antipodal stall verified; project", info)
