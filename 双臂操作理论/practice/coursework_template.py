"""Learner submission. Implement these functions before running the grader.

You may use NumPy/SciPy primitives, but do not import course reference functions
into this file: the aim is an independent implementation from the derivation.
Copy to a personal filename if desired; pass it with --submission.
"""


def fk2(q, lengths, base):
    """Return p (2,), position J (2,2); q in rad, lengths/base in metres."""
    raise NotImplementedError


def dynamics2(q, dq):
    """Return M (2,2), c (2,), g (2,) for the textbook uniform-rod model.

    lengths .5/.5 m, masses 2/1 kg, gravity 9.81 m/s^2; no friction.
    """
    raise NotImplementedError


def project_circle(seed, max_iters=50, lower=None, upper=None):
    """Return q, success, reason. Circle residual x*x+y*y-1.

    Exact reason labels: converged, invalid_seed, no_descent_step, max_iterations.
    Reject initially out-of-bounds seeds; never return success at the origin.
    """
    raise NotImplementedError


def object_targets(O, CL, CR):
    """Return left/right desired TCP transforms for one fixed-grasp object pose."""
    raise NotImplementedError


def timed_derivatives(qp, qpp, sd, sdd):
    """Return qd, qdd on the same geometric curve; include its curvature term."""
    raise NotImplementedError
