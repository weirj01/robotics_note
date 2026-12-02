"""Independent acceptance tasks for reorganised chapters 2,5,7,8 (no external test framework)."""

import json
from pathlib import Path
import numpy as np
from scipy.sparse import issparse
from closed_chain_object_centric import LocalEdge, lift_object_path, lift_leader_path, num_segments
from closed_chain_pipeline import PlanarSegment, timed_segment
from closed_chain_planning import lift, chain, cooperative_sigma
from closed_chain_manifold import projection_sample
from closed_chain_optimization import build_smoothness_hessian, build_closure_constraints


def checks():
    results = {}

    def scalar_edge(a, b):
        return LocalEdge(np.linspace(a, b, 11), lambda s: (1 - s) * a + s * b)

    def scalar(targets, ik=None, check=None, connector=scalar_edge, jump=0.2, depth=0):
        return lift_object_path(
            targets,
            ik or (lambda target, seed: np.array([target])),
            check or (lambda q: True),
            np.array([targets[0]], dtype=float),
            local_connector=connector,
            target_valid=lambda q, target: abs(q[0] - target) < 1e-8,
            interpolate=lambda a, b, s: (1 - s) * a + s * b,
            max_jump=jump,
            max_refinements=depth,
        )

    path, info = scalar([0.0, 0.1])
    assert path is not None and abs(info["edges"][0].at(0.5)[0] - 0.05) < 1e-10
    results["scalar_success_and_retained_curve"] = info["reason"]
    for code, kwargs in [
        ("IK_FAILED", dict(ik=lambda t, s: None)),
        ("TARGET_MISMATCH", dict(ik=lambda t, s: np.array([0.0]))),
        ("STATE_INVALID", dict(check=lambda q: q[0] < 0.05)),
        ("JOINT_JUMP", dict(jump=0.02)),
        ("EDGE_INVALID", dict(connector=lambda a, b: None)),
    ]:
        path, info = scalar([0.0, 0.1], **kwargs)
        assert path is None and info["reason"] == code, info
        assert len(info["validated_prefix"]) == 1
        results[code] = "rejected"
    path, info = scalar([0.0, 0.1], jump=0.02, depth=4)
    assert path is not None and info["refinements"] > 0 and abs(path[-1, 0] - 0.1) < 1e-9
    results["refinement_recovery"] = dict(
        attempts=info["attempts"], refinements=info["refinements"]
    )

    # Both endpoints satisfy closure and the jump bound; linear interpolation fails.
    circle = lambda angle: np.array([np.cos(angle), np.sin(angle)])
    on_circle = lambda q: abs(q @ q - 1) < 1e-10
    target_ok = lambda q, angle: np.linalg.norm(q - circle(angle)) < 1e-8

    def straight(a, b):
        samples = np.linspace(a, b, 21)
        return scalar_edge(a, b) if all(on_circle(q) for q in samples) else None

    def arc(a, b):
        alpha, beta = np.arctan2(a[1], a[0]), np.arctan2(b[1], b[0])
        at = lambda s: circle((1 - s) * alpha + s * beta)
        return LocalEdge(np.array([at(s) for s in np.linspace(0, 1, 21)]), at)

    for connector, expected in [(straight, False), (arc, True)]:
        path, info = lift_object_path(
            [0.0, np.arcsin(0.1)],
            lambda t, q: circle(t),
            on_circle,
            circle(0),
            local_connector=connector,
            target_valid=target_ok,
            interpolate=lambda a, b, s: (1 - s) * a + s * b,
            max_refinements=0,
        )
        assert (path is not None) == expected
    midpoint = (circle(0) + circle(np.arcsin(0.1))) / 2
    results["circle_edge_contrast"] = dict(
        linear_midpoint_residual=float(midpoint @ midpoint - 1), straight="rejected", arc="accepted"
    )

    # A valid scalar node path crosses a forbidden region: the connector must reject.
    def avoid(a, b):
        edge = scalar_edge(a, b)
        return edge if all(abs(q[0]) > 0.02 for q in edge.samples) else None

    path, info = scalar([-0.06, 0.06], check=lambda q: abs(q[0]) > 0.02, connector=avoid)
    assert path is None and info["reason"] == "EDGE_INVALID"
    results["forbidden_interval"] = "rejected"

    def unverified(a, b):
        return LocalEdge(np.linspace(a, b, 3), lambda s: (1 - s) * a + s * b, "unknown")

    path, info = scalar([0.0, 0.1], connector=unverified)
    assert path is None and info["reason"] == "EDGE_INVALID"
    results["unknown_edge_not_accepted"] = "rejected"

    # Analytic leader/follower interface with a fixed relative translation.
    def fk_left(q):
        T = np.eye(4)
        T[0, 3] = q[0]
        return T

    relative = np.eye(4)
    relative[0, 3] = 1
    path, info = lift_leader_path(
        [[0.0], [0.1], [0.2]],
        lambda T, seed: np.array([T[0, 3]]),
        fk_left,
        relative,
        lambda q: abs(q[1] - q[0] - 1) < 1e-10,
        np.array([0.0, 1.0]),
        local_connector=scalar_edge,
        follower_target_valid=lambda q, T: abs(q[0] - T[0, 3]) < 1e-9,
    )
    assert path is not None and np.allclose(path[-1], [0.2, 1.2])
    results["leader_follower_preserves_master"] = path[-1].tolist()
    assert num_segments(0, np.pi / 2, 0.1, 0.03, np.deg2rad(2)) == 45
    assert num_segments(0.1, np.pi / 6, np.hypot(0.3, 0.2), 0.01, np.deg2rad(2)) == 29
    results["density_counts"] = dict(angle_limited=45, textbook=29)

    raw = iter([np.array([-1.0]), np.array([1.0])])
    candidate = projection_sample(lambda: next(raw), lambda q: q, lambda q: q[0] > 0, max_trials=2)
    assert candidate[0] == 1
    results["retry_sampler_matches_text"] = "passed"
    from closed_chain_manifold import tangent_sample

    fixed = tangent_sample(np.array([1.0]), lambda q: np.eye(1), 0.1, np.random.default_rng(42))
    assert np.array_equal(fixed, [1.0])
    results["zero_dimensional_tangent"] = "unchanged candidate; no division by zero"

    qa = lift(np.array([0.09, 0.68, -0.95]))
    qb = lift(np.array([0.10, 0.70, -1.0]))
    segment = PlanarSegment(qa, qb)
    errors = []
    for s in [0.1, 0.4, 0.8]:
        q, qp, qpp = segment.derivatives(s)
        h = 1e-4
        fd1 = (segment.at(s + h) - segment.at(s - h)) / (2 * h)
        fd2 = (segment.at(s + h) - 2 * q + segment.at(s - h)) / h**2
        errors.append([float(max(abs(qp - fd1))), float(max(abs(qpp - fd2)))])
    assert np.max(errors) < 2e-5, errors
    # Independent time differentiation does not reuse the implicit derivative formula.
    t, q, qd, qdd = timed_segment(segment, np.ones(4), 2 * np.ones(4))
    T = t[-1]
    elapsed = 0.37 * T
    h = 1e-4

    def at_time(t):
        r = t / T
        s = 10 * r**3 - 15 * r**4 + 6 * r**5
        return segment.at(s)

    fdv = (at_time(elapsed + h) - at_time(elapsed - h)) / (2 * h)
    fda = (at_time(elapsed + h) - 2 * at_time(elapsed) + at_time(elapsed - h)) / h**2
    from closed_chain_planning import quintic

    st, sd, sdd = quintic(elapsed, T)
    _, qp, qpp = segment.derivatives(st)
    assert np.max(abs(fdv - qp * sd)) < 2e-5
    assert np.max(abs(fda - (qpp * sd**2 + qp * sdd))) < 2e-5
    assert np.max(abs(qd[[0, -1]])) < 1e-10 and np.max(abs(qdd[[0, -1]])) < 1e-10
    results["implicit_path_derivatives_fd"] = errors
    results["time_derivative_fd_and_stop_boundary"] = "passed"

    # Verify the planar object Jacobian's directional capability independently
    # through an allowed joint displacement and actual object pose differences.
    from closed_chain_planning import pose

    _, J = chain(qa)
    _, _, V = np.linalg.svd(J[None, :], full_matrices=True)
    Z = V[1:].T
    h = 1e-6
    numerical = np.column_stack(
        [(pose(qa + h * Z[:, i]) - pose(qa - h * Z[:, i])) / (2 * h) for i in range(3)]
    )
    sigma = np.linalg.svd(np.diag([2.0, 2.0, 1.0]) @ numerical, compute_uv=False)[-1]
    assert abs(sigma - cooperative_sigma(qa)) < 1e-7
    results["cooperative_sigma_independent_pose_fd_error"] = float(
        abs(sigma - cooperative_sigma(qa))
    )
    H, Hs = build_smoothness_hessian(3, 4)
    A, b = build_closure_constraints([qa, qb], chain)
    assert issparse(H) and H.shape == (12, 12) and A.shape == (2, 8) and b.shape == (2,)
    results["sparse_source_module_shapes"] = "passed; OSQP adapter not run"
    from closed_chain_planning import plan

    failed, iterations = plan(qa, qb, max_iter=0)
    assert failed is None and iterations == 0
    results["zero_search_budget"] = "failure without traceback"
    return results


if __name__ == "__main__":
    output = checks()
    path = Path(__file__).resolve().parent / "results/03_closed_chain_checks.json"
    path.write_text(json.dumps(output, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(output, ensure_ascii=False, indent=2))
