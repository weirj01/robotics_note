"""Circle SQP with a fixed positive definite Hessian and projected trial acceptance."""

import numpy as np
from scipy.sparse import diags, kron, eye
from closed_chain_manifold import project, circle_phi, circle_jac


def difference_matrices(n, d):
    D1 = diags([-np.ones(n - 1), np.ones(n - 1)], [0, 1], shape=(n - 1, n))
    D2 = diags([np.ones(n - 2), -2 * np.ones(n - 2), np.ones(n - 2)], [0, 1, 2], shape=(n - 2, n))
    return kron(D1, eye(d)), kron(D2, eye(d))


def circle_sqp(q, target, it=20):
    q = np.array(q, float)
    target = np.array(target, float)
    history = []
    for _ in range(it):
        J = circle_jac(q)
        g = q - target
        d = -g - J.T @ np.linalg.solve(J @ J.T, circle_phi(q) - J @ g)
        d *= min(1, 0.3 / max(np.linalg.norm(d), 1e-15))
        p, _ = project(q + d, circle_phi, circle_jac)
        if p is None or np.linalg.norm(p - target) >= np.linalg.norm(q - target) - 1e-12:
            break
        q = p
        history.append(0.5 * np.linalg.norm(q - target) ** 2)
    return q, history


if __name__ == "__main__":
    q, h = circle_sqp([1, 0], [1, 1])
    assert np.linalg.norm(q - np.ones(2) / np.sqrt(2)) < 1e-5 and all(np.diff(h) < 0)
    D1, D2 = difference_matrices(5, 2)
    assert D1.shape == (8, 10) and D2.shape == (6, 10)
    print("circle SQP", q, "accepted", len(h), "cost", h[-1])


def build_smoothness_hessian(num_points, dof, w_length=1.0, w_smooth=10.0, w_ref=0.01):
    """Retain PDF 453-454 sparse construction; all points included at this stage."""
    D1, D2 = difference_matrices(num_points, dof)
    Hs = w_length * (D1.T @ D1) + w_smooth * (D2.T @ D2)
    return (Hs + w_ref * eye(num_points * dof)).tocsc(), Hs.tocsc()


def build_closure_constraints(path, residual_jacobian):
    """PDF 455 generalized to m residual rows/node; returns A deltaQ = -Phi."""
    from scipy.sparse import block_diag, csc_matrix

    pairs = [residual_jacobian(q) for q in path]
    blocks = [csc_matrix(np.atleast_2d(J)) for e, J in pairs]
    return block_diag(blocks, format="csc"), -np.concatenate([np.atleast_1d(e) for e, J in pairs])


def solve_sparse_qp(P, gradient, A, lower, upper):
    """Optional OSQP adapter: min .5*d'P*d+g'd, lower<=A*d<=upper.

    Source algorithm preserved as an optional path, not a required dependency.
    Fixed endpoints must be eliminated consistently before passing P,g,A.
    This adapter is not part of the tested NumPy/SciPy-only pipeline.
    """
    import osqp
    from scipy.sparse import csc_matrix, triu

    solver = osqp.OSQP()
    solver.setup(
        P=triu(csc_matrix(P)).tocsc(),
        q=np.asarray(gradient),
        A=csc_matrix(A),
        l=np.asarray(lower),
        u=np.asarray(upper),
        verbose=False,
        eps_abs=1e-7,
        eps_rel=1e-7,
    )
    result = solver.solve()
    if result.info.status_val != 1:
        raise RuntimeError(result.info.status)
    return result.x
