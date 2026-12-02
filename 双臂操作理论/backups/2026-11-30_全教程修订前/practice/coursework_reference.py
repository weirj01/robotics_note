"""Worked answers for milestones A-E; consult after attempting the template."""
import numpy as np


def fk2(q, lengths, base):
    a, b = q
    l1, l2 = lengths
    p = np.array(base)+[l1*np.cos(a)+l2*np.cos(a+b), l1*np.sin(a)+l2*np.sin(a+b)]
    J = np.array([[-l1*np.sin(a)-l2*np.sin(a+b), -l2*np.sin(a+b)],
                  [l1*np.cos(a)+l2*np.cos(a+b), l2*np.cos(a+b)]])
    return p, J


def dynamics2(q, dq):
    a, b = q
    da, db = dq
    # Assemble inertia directly from the two COM Jacobians and angular velocities.
    e = lambda x: np.array([-np.sin(x), np.cos(x)])
    J1 = np.column_stack([.25*e(a), np.zeros(2)])
    J2 = np.column_stack([.5*e(a)+.25*e(a+b), .25*e(a+b)])
    M = 2*J1.T@J1+J2.T@J2+(2*.5**2/12)*np.diag([1., 0.])+(.5**2/12)*np.ones((2, 2))
    c = .125*np.sin(b)*np.array([-2*da*db-db**2, da**2])
    g = 9.81*np.array([np.cos(a)+.25*np.cos(a+b), .25*np.cos(a+b)])
    return M, c, g


def project_circle(seed, max_iters=50, lower=None, upper=None):
    q = np.asarray(seed, float).copy()
    lo = np.full(2, -np.inf) if lower is None else np.asarray(lower)
    hi = np.full(2, np.inf) if upper is None else np.asarray(upper)
    if np.any(q < lo) or np.any(q > hi):
        return q, False, 'invalid_seed'
    for k in range(max_iters+1):
        error = q@q-1
        if abs(error) <= 1e-8:
            return q, True, 'converged'
        if k == max_iters:
            return q, False, 'max_iterations'
        if q@q < 1e-24:
            return q, False, 'no_descent_step'
        delta = -q*error/(2*(q@q))
        delta *= min(1., .2/max(np.linalg.norm(delta), 1e-15))
        for retry in range(15):
            trial = q+delta*2.**(-retry)
            if (np.all(trial >= lo) and np.all(trial <= hi) and abs(trial@trial-1) < abs(error)):
                q = trial
                break
        else:
            return q, False, 'no_descent_step'
    raise AssertionError('unreachable')


def object_targets(O, CL, CR):
    return O@CL, O@CR


def timed_derivatives(qp, qpp, sd, sdd):
    return np.asarray(qp)*sd, np.asarray(qpp)*sd**2+np.asarray(qp)*sdd
