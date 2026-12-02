"""Planar pin-grasp teaching model; numpy/scipy only. Not a robot controller."""

from pathlib import Path
import numpy as np
from scipy.optimize import minimize, LinearConstraint, Bounds

L = 0.5
BAR = 0.4
BL = np.array([-0.5, 0])
BR = -BL
OBS = np.array([0, 0.6])
R = 0.08
MARGIN = 0.015


def fk(q, b):
    a, c = q
    e = b + L * np.array([np.cos(a), np.sin(a)])
    p = e + L * np.array([np.cos(a + c), np.sin(a + c)])
    J = L * np.array(
        [[-np.sin(a) - np.sin(a + c), -np.sin(a + c)], [np.cos(a) + np.cos(a + c), np.cos(a + c)]]
    )
    return e, p, J


def chain(q):
    _, p, A = fk(q[:2], BL)
    _, r, B = fk(q[2:], BR)
    d = r - p
    n = np.linalg.norm(d)
    return n - BAR, np.r_[-d @ A, d @ B] / max(n, 1e-15)


def project(q):
    q = np.array(q, float)
    for _ in range(40):
        e, J = chain(q)
        if abs(e) < 1e-9:
            return q if np.max(abs(q)) <= np.pi else None
        d = -J * e / (J @ J + 1e-6)
        d *= min(1, 0.15 / max(np.linalg.norm(d), 1e-15))
        q += d
        if np.max(abs(q)) > np.pi:
            return None
    return None


def ik(p, b, sign):
    x, y = p - b
    c = (x * x + y * y - 2 * L * L) / (2 * L * L)
    if abs(c) > 1:
        return None
    v = sign * np.arccos(c)
    a = np.arctan2(y, x) - np.arctan2(L * np.sin(v), L + L * np.cos(v))
    return np.array([a, v])


def lift(x, signs=(-1, 1)):
    d = BAR / 2 * np.array([np.cos(x[2]), np.sin(x[2])])
    a = ik(x[:2] - d, BL, signs[0])
    b = ik(x[:2] + d, BR, signs[1])
    return None if a is None or b is None else np.r_[a, b]


def pose(q):
    _, a, _ = fk(q[:2], BL)
    _, b, _ = fk(q[2:], BR)
    d = b - a
    return np.r_[(a + b) / 2, np.arctan2(d[1], d[0])]


def distances(q):
    a, p, _ = fk(q[:2], BL)
    b, r, _ = fk(q[2:], BR)

    def dist(x, y):
        d = y - x
        t = np.clip((OBS - x) @ d / max(d @ d, 1e-15), 0, 1)
        return np.linalg.norm(OBS - x - t * d) - R

    return np.array([dist(x, y) for x, y in [(BL, a), (a, p), (BR, b), (b, r), (p, r)]])


def valid(q):
    return (
        q is not None
        and np.max(abs(q)) <= np.pi
        and abs(chain(q)[0]) < 1e-6
        and min(distances(q)) >= MARGIN
    )


def connect(a, b, res=0.008):
    x = pose(a)
    d = pose(b) - x
    d[2] = (d[2] + np.pi) % (2 * np.pi) - np.pi
    n = max(2, int(np.ceil((np.linalg.norm(d[:2]) + BAR / 2 * abs(d[2])) / res)))
    out = [a]
    signs = np.sign(a[[1, 3]])
    if 0 in signs:
        return None
    for t in np.linspace(0, 1, n + 1)[1:]:
        q = lift(x + t * d, signs)
        if not valid(q) or np.linalg.norm(q - out[-1]) > 0.2:
            return None
        out.append(q)
    if np.linalg.norm(out[-1] - b) > 1e-6:
        return None
    out[-1] = b
    return np.array(out)


def plan(start, goal, seed=42, max_iter=3000, tangent=False):
    assert valid(start) and valid(goal)
    rng = np.random.default_rng(seed)
    A = [(start, -1, None)]
    B = [(goal, -1, None)]
    roots = A

    def extend(T, target):
        i = int(np.argmin([np.linalg.norm(q - target) for q, _, _ in T]))
        q = T[i][0]
        d = target - q
        old = np.linalg.norm(d)
        if old < 1e-10:
            return 2, i
        if old <= 0.15 and valid(target):
            edge = connect(q, target)
            if edge is not None:
                T.append((target, i, edge))
                return 2, len(T) - 1
        if tangent:
            _, J = chain(q)
            d -= J * (J @ d) / max(J @ J, 1e-15)
        trial = q + d * min(1, 0.15 / max(np.linalg.norm(d), 1e-15))
        p = project(trial)
        if (
            not valid(p)
            or np.linalg.norm(p - trial) > 0.1125
            or np.linalg.norm(p - target) >= old - 1e-6
        ):
            return 0, i
        edge = connect(q, p)
        if edge is None:
            return 0, i
        T.append((p, i, edge))
        return 1, len(T) - 1

    def trace(T, i):
        edges = []
        while T[i][1] >= 0:
            _, parent, edge = T[i]
            edges.append(edge)
            i = parent
        return np.concatenate([T[i][0][None, :]] + [e[1:] for e in edges[::-1]])

    for k in range(max_iter):
        target = B[0][0] if rng.random() < 0.1 else rng.uniform(-np.pi, np.pi, 4)
        st, i = extend(A, target)
        if st:
            for _ in range(100):
                st, j = extend(B, A[i][0])
                if st != 1:
                    break
            if st == 2:
                a, b = trace(A, i), trace(B, j)
                if A is not roots:
                    a, b = b, a
                return np.concatenate([a, b[::-1][1:]]), k + 1
        A, B = B, A
    return None, max_iter


def shortcut(path, seed=3, iters=80):
    rng = np.random.default_rng(seed)
    p = path.copy()
    length = lambda a: np.linalg.norm(np.diff(a, axis=0), axis=1).sum()
    for _ in range(iters):
        i, j = sorted(rng.integers(0, len(p), 2))
        if j - i < 2:
            continue
        e = connect(p[i], p[j])
        if e is not None and length(e) < length(p[i : j + 1]) - 1e-8:
            p = np.concatenate([p[:i], e, p[j + 1 :]])
    return p


def dense_path(p):
    edges = [connect(a, b) for a, b in zip(p[:-1], p[1:])]
    return (
        None if any(e is None for e in edges) else np.concatenate([p[:1]] + [e[1:] for e in edges])
    )


def cooperative_sigma(q, length_scale=0.5):
    """Smallest singular value of scaled object Jacobian restricted to closure tangent."""
    _, left, JL = fk(q[:2], BL)
    _, right, JR = fk(q[2:], BR)
    rod = right - left
    length = np.linalg.norm(rod)
    normal = np.array([-rod[1], rod[0]]) / length
    # Object coordinates: midpoint x,y [m], rod yaw [rad].
    JO = np.vstack([0.5 * np.column_stack([JL, JR]), np.r_[-normal @ JL, normal @ JR] / length])
    _, Jc = chain(q)
    _, singular, Vt = np.linalg.svd(Jc[None, :], full_matrices=True)
    if singular[0] < 1e-10:
        raise ValueError("nonregular closure")
    Z = Vt[1:].T  # (4,3), orthonormal basis of the scalar-constraint nullspace
    Jeff = np.diag([1 / length_scale, 1 / length_scale, 1.0]) @ JO @ Z
    return np.linalg.svd(Jeff, compute_uv=False)[-1]


def optimize(p, iters=12, sigma_weight=0.0, sigma_safe=0.4):
    """Feasible small dense SQP baseline; optional cooperative-singularity soft term.

    N is the number of nodes here, so (N-2)*4 internal variables remain.
    The source text uses N+1 nodes instead: translate this convention explicitly.
    """
    p = np.asarray(p).copy()
    ref = p.copy()
    N, n = p.shape
    internal = np.arange(n, (N - 1) * n)
    D1 = np.diff(np.eye(N), axis=0)
    D2 = np.diff(np.eye(N), n=2, axis=0)
    Hsmooth = np.kron(D1.T @ D1 + 4 * D2.T @ D2, np.eye(n))
    H = Hsmooth + 0.01 * np.eye(N * n)
    B = H[np.ix_(internal, internal)]

    def sigma_residual(path):
        return np.array([max(0.0, sigma_safe - cooperative_sigma(q)) for q in path[1:-1]])

    def cost(path):
        base = 0.5 * path.ravel() @ Hsmooth @ path.ravel() + 0.005 * np.sum((path - ref) ** 2)
        return base + sigma_weight * np.sum(sigma_residual(path) ** 2) if sigma_weight else base

    history = [float(cost(p))]
    dense = dense_path(p)
    if dense is None:
        raise ValueError("initial path is not valid under the actual connector")
    radius = 0.05
    for _ in range(iters):
        gradient = (H @ p.ravel() - 0.01 * ref.ravel())[internal]
        hessian = B.copy()
        if sigma_weight:
            residual = sigma_residual(p)  # shape (N-2,)
            Dr = np.zeros((N - 2, len(internal)))
            for i, q in enumerate(p[1:-1]):
                for j in range(n):
                    d = np.eye(n)[j] * 1e-5
                    # Finite difference of the actual hinge residual; repeated singular values
                    # and the hinge boundary are nonsmooth, so keep the trust region small.
                    rp = max(0.0, sigma_safe - cooperative_sigma(q + d))
                    rm = max(0.0, sigma_safe - cooperative_sigma(q - d))
                    Dr[i, n * i + j] = (rp - rm) / 2e-5
            gradient += 2 * sigma_weight * Dr.T @ residual
            hessian += 2 * sigma_weight * Dr.T @ Dr  # PSD Gauss-Newton model
        closure_rows, collision_rows, closure_rhs, collision_rhs = [], [], [], []
        for i, q in enumerate(p[1:-1]):
            error, J = chain(q)
            row = np.zeros(len(internal))
            row[n * i : n * (i + 1)] = J
            closure_rows.append(row)
            closure_rhs.append(-error)
            Jdistance = np.column_stack(
                [(distances(q + d) - distances(q - d)) / 2e-6 for d in np.eye(n) * 1e-6]
            )
            rows = np.zeros((5, len(internal)))
            rows[:, n * i : n * (i + 1)] = Jdistance
            collision_rows.extend(rows)
            collision_rhs.extend(MARGIN - distances(q))
        z = p.ravel()[internal]
        constraints = [
            LinearConstraint(closure_rows, closure_rhs, closure_rhs),
            LinearConstraint(collision_rows, collision_rhs, np.inf),
        ]
        bounds = Bounds(np.maximum(-radius, -np.pi - z), np.minimum(radius, np.pi - z))
        solution = minimize(
            lambda d: 0.5 * d @ hessian @ d + gradient @ d,
            np.zeros(len(internal)),
            jac=lambda d: hessian @ d + gradient,
            method="SLSQP",
            bounds=bounds,
            constraints=constraints,
            options={"ftol": 1e-10, "maxiter": 100},
        )
        if not solution.success:
            radius *= 0.5
            continue
        trial = p.copy()
        trial[1:-1] += solution.x.reshape(-1, n)
        corrected = [project(q) for q in trial[1:-1]]
        if any(q is None for q in corrected):
            radius *= 0.5
            continue
        trial[1:-1] = corrected
        candidate_edges = dense_path(trial)
        # Evaluate the corrected geometry, never the unprojected QP trial.
        if candidate_edges is not None and cost(trial) < history[-1] - 1e-10:
            p, dense = trial, candidate_edges
            history.append(float(cost(p)))
            radius = min(0.1, radius * 1.2)
        else:
            radius *= 0.5
    return p, dense, history


def quintic(t, T):
    r = np.asarray(t) / T
    return (
        10 * r**3 - 15 * r**4 + 6 * r**5,
        30 * r**2 * (1 - r) ** 2 / T,
        (60 * r - 180 * r * r + 120 * r**3) / T**2,
    )


def scalar_topp(s, cap, a):
    s = np.asarray(s)
    cap = np.asarray(cap)
    ds = np.diff(s)
    if len(s) < 2 or cap.shape != s.shape or np.any(ds <= 0) or np.any(cap < 0) or a <= 0:
        raise ValueError("invalid inputs")
    k = cap**2
    k[-1] = 0
    for i in range(len(s) - 2, -1, -1):
        k[i] = min(k[i], k[i + 1] + 2 * a * ds[i])
    x = np.zeros(len(s))
    for i in range(len(ds)):
        x[i + 1] = min(k[i + 1], x[i] + 2 * a * ds[i])
    v = np.sqrt(x)
    den = v[:-1] + v[1:]
    if np.any(den <= 0):
        raise ValueError("untraversable segment")
    return np.r_[0, np.cumsum(2 * ds / den)], v, np.diff(x) / (2 * ds)


def main():
    a = lift(np.array([0.06283879, 0.44643266, 0.89104289]))
    b = lift(np.array([0.18920309, 0.34068931, -1.73061749]))
    print("endpoints", valid(a), valid(b))
    assert connect(a, b) is None
    p, k = plan(a, b)
    assert p is not None
    assert all(valid(q) for q in p)
    print("plan:", k, len(p), "closure", max(abs(chain(q)[0]) for q in p))
    p = shortcut(p)
    print("shortcut:", len(p))
    ids = np.unique(np.linspace(0, len(p) - 1, 18).astype(int))
    small = p[ids]
    if dense_path(small) is None:
        ids = [0]
        i = 0
        while i < len(p) - 1:
            j = min(i + 12, len(p) - 1)
            while j > i + 1 and connect(p[i], p[j]) is None:
                j -= 1
            ids.append(j)
            i = j
        small = p[ids]
    q, d, h = optimize(small, iters=5)
    assert all(valid(v) for v in d)
    print("optimization:", len(h) - 1, h[0], h[-1])
    assert h[-1] <= h[0]
    s = np.linspace(0, 1, 101)
    cap = 1.2 - 0.9 * np.exp(-(((s - 0.65) / 0.09) ** 4))
    t, v, u = scalar_topp(s, cap, 2)
    assert np.all(v <= cap + 1e-10) and np.max(abs(u)) <= 2 + 1e-10
    print("scalar TOPP:", t[-1])
    output = Path(__file__).resolve().parent / "results" / "03_closed_chain_planning.npz"
    output.parent.mkdir(parents=True, exist_ok=True)
    np.savez(output, raw=p, optimized=d, t=t, v=v)


if __name__ == "__main__":
    main()
