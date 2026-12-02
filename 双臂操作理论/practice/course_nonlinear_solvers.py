"""Book I residual solvers and book II local joint task solver.

Added during the 2026-11-30 reorganisation. Not executed or numerically
validated in that editing session. SI units; additive revolute coordinates.
The joint solver uses SciPy SLSQP only as a small dense QP backend, not as
an undocumented replacement for the nonlinear outer loop taught in the text.
"""
from dataclasses import dataclass
import numpy as np
from scipy.optimize import minimize


@dataclass
class SolveResult:
    q: np.ndarray
    success: bool
    reason: str
    history: list


def central_jacobian(fn, q, step=1e-6):
    """Differentiate the final vector residual; never a geometric-J substitute."""
    q = np.asarray(q, dtype=float)
    cols = []
    for i in range(q.size):
        d = np.zeros_like(q)
        d[i] = step
        cols.append((np.asarray(fn(q+d))-np.asarray(fn(q-d)))/(2*step))
    return np.column_stack(cols)


def solve_residual(seed, residual, jacobian=None, *, lower=None, upper=None,
                   scale=None, tolerance=1e-6, damping=1e-3, max_step=.2,
                   max_iters=80, validity=None):
    """Damped residual iteration, bounded backtracking, explicit final check.

    Success means scaled infinity-norm residual <= tolerance, joint bounds
    and the optional final-state predicate. It says nothing about the path
    from seed to result or about a globally nearest constrained point.
    """
    q = np.asarray(seed, float).copy()
    lo = np.full_like(q, -np.inf) if lower is None else np.broadcast_to(lower, q.shape)
    hi = np.full_like(q, np.inf) if upper is None else np.broadcast_to(upper, q.shape)
    if (q.ndim != 1 or not np.all(np.isfinite(q)) or np.any(lo > hi)
            or damping <= 0 or tolerance <= 0 or max_step <= 0 or max_iters < 0):
        raise ValueError('finite vector, ordered bounds and positive settings required')
    history = []
    def finish(ok, why):
        return SolveResult(q.copy(), ok, why, history.copy())
    if np.any(q < lo) or np.any(q > hi):
        return finish(False, 'invalid_seed')
    e0 = np.atleast_1d(residual(q)).astype(float)
    scales = np.ones_like(e0) if scale is None else np.asarray(scale, float)
    if scales.shape != e0.shape or np.any(scales <= 0) or not np.all(np.isfinite(scales)):
        raise ValueError('one positive finite scale per residual component required')
    for k in range(max_iters+1):
        e = np.atleast_1d(residual(q))/scales
        if not np.all(np.isfinite(e)):
            return finish(False, 'nonfinite_residual')
        history.append(dict(iteration=k, residual_inf=float(np.linalg.norm(e, np.inf))))
        if np.linalg.norm(e, np.inf) <= tolerance:
            ok = validity is None or bool(validity(q))
            return finish(ok, 'converged' if ok else 'invalid_final_state')
        if k == max_iters:
            return finish(False, 'max_iterations')
        J = (central_jacobian(residual, q) if jacobian is None else np.asarray(jacobian(q)))/scales[:, None]
        if J.shape != (e.size, q.size) or not np.all(np.isfinite(J)):
            return finish(False, 'invalid_jacobian')
        d = -J.T @ np.linalg.solve(J@J.T+damping*damping*np.eye(e.size), e)
        d *= min(1., max_step/max(np.linalg.norm(d), 1e-30))
        slope = float((J.T@e)@d)
        if slope >= -1e-18:
            return finish(False, 'no_descent_step')
        old = .5*float(e@e)
        for j in range(20):
            alpha = 2.**(-j)
            trial = q+alpha*d
            if np.any(trial < lo) or np.any(trial > hi):
                continue
            et = np.atleast_1d(residual(trial))/scales
            if np.all(np.isfinite(et)) and .5*(et@et) <= old+1e-4*alpha*slope:
                q = trial
                history[-1]['alpha'] = alpha
                break
        else:
            return finish(False, 'no_descent_step')


def analytic_ik_2r(target, lengths=(.5, .5), base=(0., 0.), branch=1):
    """A chosen 2R position branch; q2's sign distinguishes the two branches."""
    l1, l2 = lengths
    if min(l1, l2) <= 0 or branch not in (-1, 1):
        raise ValueError('positive lengths and branch in {-1,1} required')
    x, y = np.asarray(target, float)-np.asarray(base, float)
    c = (x*x+y*y-l1*l1-l2*l2)/(2*l1*l2)
    if not np.isfinite(c) or c < -1.-1e-12 or c > 1.+1e-12:
        return None
    q2 = branch*np.arccos(np.clip(c, -1., 1.))
    q1 = np.arctan2(y, x)-np.arctan2(l2*np.sin(q2), l1+l2*np.cos(q2))
    return np.array([q1, q2])


def numeric_ik_2r(target, seed, lengths=(.5, .5), base=(0., 0.), **options):
    from math_foundations_models import planar_2r
    target = np.asarray(target, float)
    return solve_residual(seed,
        lambda q: planar_2r(q, lengths, base)[0]-target,
        lambda q: planar_2r(q, lengths, base)[1], **options)


def follower_ik(left_q, right_seed, left_fk, right_fk, relative_target, **options):
    """Given a fixed valid left configuration, solve the right pose IK.

    FK callbacks return 4x4 poses in the same base; relative_target is
    T_L^-1 T_R. Options and final-state guarantee are solve_residual's.
    The caller must check the combined dual state/collision and any path.
    This adapter was not executed during the reorganisation.
    """
    from closed_chain_spatial_core import inv_se3, log_se3
    right_target = np.asarray(left_fk(np.asarray(left_q, float))) @ np.asarray(relative_target)
    inverse_target = inv_se3(right_target)
    return solve_residual(right_seed,
        lambda qr: log_se3(inverse_target @ np.asarray(right_fk(qr))), **options)


def _dense_qp(H, f, Aeq, beq, Aineq, bineq, lower, upper):
    """Solve min .5*d'H*d+f'd, Aeq*d=beq, Aineq*d>=bineq.

    The backend solves this frozen convex subproblem only. Independently
    check primal feasibility before the outer iteration trusts its result.
    """
    n = f.size
    constraints = []
    if Aeq.shape[0]:
        constraints.append(dict(type='eq', fun=lambda d: Aeq@d-beq,
                                jac=lambda d: Aeq))
    if Aineq.shape[0]:
        constraints.append(dict(type='ineq', fun=lambda d: Aineq@d-bineq,
                                jac=lambda d: Aineq))
    result = minimize(lambda d: .5*d@H@d+f@d, np.zeros(n),
        jac=lambda d: H@d+f, bounds=list(zip(lower, upper)),
        constraints=constraints, method='SLSQP',
        options=dict(ftol=1e-11, maxiter=200))
    d = np.asarray(result.x)
    eq_ok = not Aeq.shape[0] or np.linalg.norm(Aeq@d-beq, np.inf) <= 1e-6
    ineq_ok = not Aineq.shape[0] or np.min(Aineq@d-bineq) >= -1e-8
    ok = bool(result.success and np.all(np.isfinite(d)) and eq_ok and ineq_ok
              and np.all(d >= lower-1e-8) and np.all(d <= upper+1e-8))
    return (d if ok else None), str(result.message)


def solve_joint_task(seed, object_error, closure, inequalities, *, lower, upper,
                     task_scale=None, closure_scale=None, jac_object=None,
                     jac_closure=None, jac_inequalities=None, tolerance=1e-3,
                     inequality_tolerance=1e-9, max_iters=60, trust_radius=.1,
                     damping=1e-2, penalty=100., validity=None):
    """Local object task + closed chain + h(q)>=0, complete nonlinear loop.

    Seed must satisfy joint bounds and nonlinear inequalities; closure may
    be nonzero. Hard linear closure is attempted first. If its QP fails,
    a closure-restoration QP is tried, with all inequalities still hard.
    Only nonlinear residuals and final state decide success. Failed local
    iteration does not prove global infeasibility. No collision/path claim.
    """
    q = np.asarray(seed, float).copy()
    lo, hi = np.broadcast_to(lower, q.shape), np.broadcast_to(upper, q.shape)
    if (q.ndim != 1 or not np.all(np.isfinite(q)) or np.any(lo > hi)
            or min(tolerance, trust_radius, damping, penalty) <= 0 or max_iters < 0):
        raise ValueError('invalid solver configuration')
    history = []
    def finish(ok, why): return SolveResult(q.copy(), ok, why, history.copy())
    def h_at(x): return np.atleast_1d(inequalities(x)).astype(float)
    h0 = h_at(q)
    if (np.any(q < lo) or np.any(q > hi) or not np.all(np.isfinite(h0))
            or np.any(h0 < -inequality_tolerance)):
        return finish(False, 'invalid_seed')
    es = np.ones_like(object_error(q)) if task_scale is None else np.asarray(task_scale, float)
    cs = np.ones_like(closure(q)) if closure_scale is None else np.asarray(closure_scale, float)
    if (es.shape != np.asarray(object_error(q)).shape or cs.shape != np.asarray(closure(q)).shape
            or np.any(es <= 0) or np.any(cs <= 0)
            or not np.all(np.isfinite(es)) or not np.all(np.isfinite(cs))):
        raise ValueError('positive component scales required')
    def values(x): return np.asarray(object_error(x))/es, np.asarray(closure(x))/cs, h_at(x)
    for k in range(max_iters+1):
        e, c, h = values(q)
        if not all(np.all(np.isfinite(a)) for a in (e, c, h)):
            return finish(False, 'nonfinite_residual')
        entry = dict(iteration=k, task_inf=float(np.linalg.norm(e, np.inf)),
                     closure_inf=float(np.linalg.norm(c, np.inf)), min_h=float(h.min()) if h.size else None)
        history.append(entry)
        if (entry['task_inf'] <= tolerance and entry['closure_inf'] <= tolerance
                and np.all(h >= -inequality_tolerance)):
            ok = validity is None or bool(validity(q))
            return finish(ok, 'converged' if ok else 'invalid_final_state')
        if k == max_iters: return finish(False, 'max_iterations')
        Je = (central_jacobian(object_error, q) if jac_object is None else np.asarray(jac_object(q)))/es[:, None]
        Jc = (central_jacobian(closure, q) if jac_closure is None else np.asarray(jac_closure(q)))/cs[:, None]
        Jh = (central_jacobian(inequalities, q) if jac_inequalities is None else np.asarray(jac_inequalities(q))) if h.size else np.empty((0, q.size))
        if not all(np.all(np.isfinite(a)) for a in (Je, Jc, Jh)):
            return finish(False, 'nonfinite_jacobian')
        dl, du = np.maximum(lo-q, -trust_radius), np.minimum(hi-q, trust_radius)
        H, f = Je.T@Je+damping*damping*np.eye(q.size), Je.T@e
        d, message = _dense_qp(H, f, Jc, -c, Jh, -h, dl, du)
        phase = 'task_qp'
        if d is None:
            phase = 'closure_restoration'
            d, message = _dense_qp(Jc.T@Jc+damping*damping*np.eye(q.size),
                Jc.T@c, np.empty((0, q.size)), np.empty(0), Jh, -h, dl, du)
        entry.update(phase=phase, qp_message=message)
        if d is None: return finish(False, 'qp_failure')
        if np.linalg.norm(d, np.inf) < 1e-12: return finish(False, 'no_progress')
        # A merit-function failure is reported, never hidden by clipping q.
        accepted = False
        for _ in range(4):
            merit = .5*(e@e)+penalty*np.linalg.norm(c, 1)
            for j in range(20):
                alpha = 2.**(-j); trial = q+alpha*d
                et, ct, ht = values(trial)
                if (all(np.all(np.isfinite(a)) for a in (et, ct, ht))
                        and np.all(trial >= lo) and np.all(trial <= hi)
                        and np.all(ht >= -inequality_tolerance)
                        and .5*(et@et)+penalty*np.linalg.norm(ct, 1) < merit-1e-12):
                    q = trial; entry.update(alpha=alpha, penalty=penalty)
                    accepted = True; break
            if accepted: break
            penalty *= 10.
        if not accepted: return finish(False, 'no_merit_descent')


def synthetic_joint_problem():
    """A known feasible target; perturbed seed and every iteration still checked.

    No success or iteration count is asserted here: this module has not
    been run during the reorganisation session.
    """
    from closed_chain_spatial_model import pair
    from closed_chain_spatial_core import ClosedChain, inv_se3, log_se3
    q_target = np.tile([.2, -.45, .8, .3, -.6, .25], 2)
    (L, _), (R, _) = pair(q_target)
    O = np.eye(4); O[:3, 3] = (L[:3, 3]+R[:3, 3])/2
    chain = ClosedChain(inv_se3(O)@L, inv_se3(O)@R)
    h_min = min(L[2, 3], R[2, 3])-.03
    def object_error(q):
        (l, _), _ = pair(q)
        return log_se3(inv_se3(O)@l@inv_se3(chain.CL))
    def closure(q):
        (l, _), (r, _) = pair(q)
        return chain.residual(l, r)
    def inequalities(q):
        (l, _), (r, _) = pair(q)
        return np.array([l[2, 3]-h_min, r[2, 3]-h_min])
    return dict(seed=q_target+np.linspace(-.005, .005, 12),
                object_error=object_error, closure=closure, inequalities=inequalities,
                lower=np.full(12, -np.pi), upper=np.full(12, np.pi),
                task_scale=np.r_[np.full(3, .001), np.full(3, .01)],
                closure_scale=np.r_[np.full(3, .001), np.full(3, .01)])
