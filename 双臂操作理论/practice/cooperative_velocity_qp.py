"""One frozen cooperative velocity QP (book II, section 3.6).

Teaching implementation added 2026-11-30. Not executed in this revision.
The output certifies only the supplied linear problem at the current state;
it does not validate nonlinear integration, a motion edge, or a robot loop.
The documented small dense backend uses SciPy SLSQP, not OSQP.
"""
import numpy as np
from course_nonlinear_solvers import _dense_qp


def solve_velocity_qp(J_obj, V_des, J_eq, b_eq, *, q, q_min, q_max,
                      vmax, dt, W=None, regularization=0.01,
                      qd_prev=None, amax=None, A_col=None, b_col=None,
                      tolerance=1e-6):
    """Return {success, qd, reason, metrics}; failed qd is always None.

    q has n additive joint coordinates; all velocity columns use that order.
    J_obj maps qd to a specified object-point geometric velocity.
    J_eq @ qd = b_eq is either closure preservation or residual feedback.
    A_col @ qd <= b_col uses the book's collision-inequality convention.
    W and all task rows must already use declared compatible scales.
    Position bounds use an Euler prediction, not an entire-edge guarantee.
    Malformed data raises ValueError; backend failure does not prove infeasibility.
    """
    q = np.asarray(q, dtype=float)
    if q.ndim != 1 or not q.size or not np.all(np.isfinite(q)):
        raise ValueError('q must be a nonempty finite vector')
    n = q.size

    def vector(value, size, name, finite=True):
        a = np.asarray(value, dtype=float)
        if a.ndim == 0:
            a = np.full(size, float(a))
        if a.shape != (size,) or np.any(np.isnan(a)):
            raise ValueError(name + ': invalid shape or NaN')
        if finite and not np.all(np.isfinite(a)):
            raise ValueError(name + ': finite values required')
        return a

    def matrix(value, name):
        a = np.asarray(value, dtype=float)
        if a.ndim != 2 or a.shape[1] != n or not np.all(np.isfinite(a)):
            raise ValueError(name + ': expected finite matrix with n columns')
        return a

    if (not np.isfinite(dt) or dt <= 0 or not np.isfinite(regularization)
            or regularization <= 0 or not np.isfinite(tolerance) or tolerance <= 0):
        raise ValueError('positive finite dt, regularization and tolerance required')
    J = matrix(J_obj, 'J_obj')
    if not J.shape[0]:
        raise ValueError('object task must have at least one row')
    v = vector(V_des, J.shape[0], 'V_des')
    E = matrix(J_eq, 'J_eq')
    rhs = vector(b_eq, E.shape[0], 'b_eq')
    weights = np.eye(J.shape[0]) if W is None else np.asarray(W, dtype=float)
    if (weights.shape != (J.shape[0], J.shape[0])
            or not np.all(np.isfinite(weights))
            or not np.allclose(weights, weights.T, atol=1e-12, rtol=0)
            or np.linalg.eigvalsh(weights).min() < 0):
        raise ValueError('W must be finite symmetric positive semidefinite')
    qlo = vector(q_min, n, 'q_min', finite=False)
    qhi = vector(q_max, n, 'q_max', finite=False)
    speed = vector(vmax, n, 'vmax')
    if np.any(qlo > qhi) or np.any(speed <= 0):
        raise ValueError('ordered position limits and positive speed limits required')

    def failed(reason, **metrics):
        return dict(success=False, qd=None, reason=reason, metrics=metrics)

    if np.any(q < qlo) or np.any(q > qhi):
        return failed('invalid_state')
    lower = np.maximum(-speed, (qlo-q)/dt)
    upper = np.minimum(speed, (qhi-q)/dt)
    if (qd_prev is None) != (amax is None):
        raise ValueError('qd_prev and amax must be supplied together')
    if amax is not None:
        previous = vector(qd_prev, n, 'qd_prev')
        acceleration = vector(amax, n, 'amax')
        if np.any(acceleration <= 0):
            raise ValueError('amax must be positive')
        lower = np.maximum(lower, previous-acceleration*dt)
        upper = np.minimum(upper, previous+acceleration*dt)
    if np.any(lower > upper):
        return failed('inconsistent_bounds', lower=lower, upper=upper)
    if (A_col is None) != (b_col is None):
        raise ValueError('A_col and b_col must be supplied together')
    C = np.empty((0, n)) if A_col is None else matrix(A_col, 'A_col')
    bound = np.empty(0) if b_col is None else vector(b_col, C.shape[0], 'b_col')
    H = J.T@weights@J + regularization*np.eye(n)
    f = -J.T@weights@v
    # Backend uses >=; supplied collision rows use <=. Convert both signs.
    try:
        qd, message = _dense_qp(H, f, E, rhs, -C, -bound, lower, upper)
    except (ValueError, np.linalg.LinAlgError) as exc:
        return failed('qp_failure', backend_message=str(exc))
    if qd is None:
        return failed('qp_failure', backend_message=message)
    eq_error = float(np.max(np.abs(E@qd-rhs))) if E.shape[0] else 0.0
    col_violation = max(0.0, float(np.max(C@qd-bound))) if C.shape[0] else 0.0
    bound_violation = max(0.0, float(np.max(lower-qd)), float(np.max(qd-upper)))
    metrics = dict(equality_error=eq_error, collision_row_violation=col_violation,
                   bound_violation=bound_violation,
                   tracking_residual=J@qd-v, backend_message=message)
    if (not np.all(np.isfinite(qd))
            or max(eq_error, col_violation, bound_violation) > tolerance):
        return failed('linear_residual_rejected', **metrics)
    return dict(success=True, qd=qd.copy(), reason='linear_qp_accepted', metrics=metrics)
