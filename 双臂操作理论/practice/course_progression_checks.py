"""Independent property checks and worked-answer support for course milestones.

Run after attempting the exercises, not as a substitute for learner submissions.
No hardware or global six-dimensional planner is tested here.
"""

from pathlib import Path
import json
import sys
import numpy as np
import scipy
from scipy.spatial.transform import Rotation
from math_foundations_models import serial_fk, planar_2r, two_link_dynamics, two_link_energy
from cooperative_kinematics import project_to_manifold
from closed_chain_spatial_model import AXES, LINKS
from closed_chain_spatial_pipeline import SpatialCurve, SpatialFailure, run, Q0, BASES


def grade_submission(filename):
    """Grade independently written milestones with parameter variants.

    This is numerical task evidence, not proof of learner independence.
    """
    import importlib.util
    spec = importlib.util.spec_from_file_location('learner_coursework', filename)
    learner = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(learner)
    rng = np.random.default_rng(20261130)
    counts = dict(fk=0, dynamics=0, projection=0, targets=0, timing=0)
    for _ in range(20):
        q, dq = rng.uniform(-1., 1., (2, 2))
        lengths, base = rng.uniform(.2, .8, 2), rng.uniform(-.4, .4, 2)
        p, J = learner.fk2(q, lengths, base)
        T, JJ = serial_fk(q, np.r_[base, 0.], np.tile([0., 0., 1.], (2, 1)),
                          np.c_[lengths, np.zeros((2, 2))])
        assert np.allclose(p, T[:2, 3], atol=1e-9, rtol=0)
        assert np.allclose(J, JJ[:2], atol=1e-9, rtol=0)
        counts['fk'] += 1
        M, c, g = learner.dynamics2(q, dq)
        expected = two_link_dynamics(q, dq)
        assert all(np.allclose(v, ref, atol=1e-8, rtol=0) for v, ref in zip((M, c, g), expected))
        counts['dynamics'] += 1
        O, CL, CR = [np.eye(4) for _ in range(3)]
        for T0 in (O, CL, CR):
            T0[:3, :3] = Rotation.from_rotvec(rng.uniform(-.5, .5, 3)).as_matrix()
            T0[:3, 3] = rng.uniform(-.4, .4, 3)
        L, R = learner.object_targets(O, CL, CR)
        assert np.allclose(np.linalg.solve(L, R), np.linalg.solve(CL, CR), atol=1e-9)
        assert np.allclose(np.linalg.solve(L, O@CL), np.eye(4), atol=1e-9)
        counts['targets'] += 1
        qp, qpp = rng.normal(size=(2, 4))
        sd, sdd = rng.uniform(.1, .8), rng.uniform(-.7, .7)
        qd, qdd = learner.timed_derivatives(qp, qpp, sd, sdd)
        # Differentiate a composed local quadratic curve in actual time.
        h = 1e-4
        at = lambda t: qp*(sd*t+.5*sdd*t*t)+.5*qpp*(sd*t+.5*sdd*t*t)**2
        assert np.allclose(qd, (at(h)-at(-h))/(2*h), atol=1e-7, rtol=0)
        assert np.allclose(qdd, (at(h)+at(-h))/h**2, atol=1e-7, rtol=0)
        counts['timing'] += 1
    for seed, options, expected in [
        ([1.7, 1.2], {}, 'converged'), ([0., 0.], {}, 'no_descent_step'),
        ([1.7, 1.2], dict(max_iters=0), 'max_iterations'),
        ([2., 0.], dict(lower=[-1., -1.], upper=[1., 1.]), 'invalid_seed')]:
        q, success, reason = learner.project_circle(seed, **options)
        assert reason == expected
        assert bool(success) == (expected == 'converged')
        if success:
            assert abs(np.asarray(q)@np.asarray(q)-1) < 1e-6
        counts['projection'] += 1
    return dict(status='passed', cases=counts, seed=20261130, module=str(filename),
                independence_verified=False)


def check_foundations():
    rng = np.random.default_rng(20261129)
    fk_error, jac_error, mass_error, gravity_error, coriolis_error, power_error = [0.]*6
    h = 1e-6
    for _ in range(25):
        q, dq, ddq = rng.uniform(-1., 1., (3, 2))
        axes = np.tile([0., 0., 1.], (2, 1))
        links = np.array([[.5, 0., 0.], [.5, 0., 0.]])
        T, J = serial_fk(q, [0., 0., 0.], axes, links)
        p, Jp = planar_2r(q)
        fk_error = max(fk_error, float(np.max(abs(T[:2, 3]-p))))
        jac_error = max(jac_error, float(np.max(abs(J[:2]-Jp))))
        def energy_mass(position):
            kinetic = lambda v: two_link_energy(position, v)[0]
            m11, m22 = 2*kinetic([1., 0.]), 2*kinetic([0., 1.])
            m12 = kinetic([1., 1.])-m11/2-m22/2
            return np.array([[m11, m12], [m12, m22]])
        M, c, g = two_link_dynamics(q, dq)
        mass_error = max(mass_error, float(np.max(abs(M-energy_mass(q)))))
        dg = np.array([(two_link_energy(q+d, dq)[1]-two_link_energy(q-d, dq)[1])/(2*h)
                       for d in np.eye(2)*h])
        gravity_error = max(gravity_error, float(max(abs(g-dg))))
        dM = np.array([(energy_mass(q+d)-energy_mass(q-d))/(2*h) for d in np.eye(2)*h])
        cc = np.array([sum(.5*(dM[k, i, j]+dM[j, i, k]-dM[i, j, k])*dq[j]*dq[k]
                           for j in range(2) for k in range(2)) for i in range(2)])
        coriolis_error = max(coriolis_error, float(max(abs(c-cc))))
        Eplus = sum(two_link_energy(q+h*dq, dq+h*ddq))
        Eminus = sum(two_link_energy(q-h*dq, dq-h*ddq))
        power_error = max(power_error, float(abs((Eplus-Eminus)/(2*h)-dq@(M@ddq+c+g))))
        assert np.min(np.linalg.eigvalsh(M)) > 0
    assert fk_error < 1e-12 and jac_error < 1e-12 and mass_error < 1e-12
    assert max(gravity_error, coriolis_error, power_error) < 2e-8
    # 3-D geometric Jacobian checked against FK perturbations, not its cross-product formula.
    spatial_error = 0.
    for _ in range(12):
        q = Q0[:6]+rng.uniform(-.05, .05, 6)
        _, J = serial_fk(q, BASES[0], AXES, LINKS)
        columns = []
        for d in np.eye(6)*h:
            plus = serial_fk(q+d, BASES[0], AXES, LINKS)[0]
            minus = serial_fk(q-d, BASES[0], AXES, LINKS)[0]
            columns.append(np.r_[plus[:3, 3]-minus[:3, 3],
                                 Rotation.from_matrix(plus[:3, :3]@minus[:3, :3].T).as_rotvec()]/(2*h))
        spatial_error = max(spatial_error, float(np.max(abs(J-np.column_stack(columns)))))
    assert spatial_error < 1e-8
    # Object inertia pulled back into a two-slider closed chain, checked by Newton's law.
    B = np.array([[.5, .5]])
    masses, payload = np.array([2., 3.]), 4.
    M = np.diag(masses)+payload*B.T@B
    Jc = np.array([[1., -1.]])
    tau = np.array([70., 50.])
    rhs = tau-(masses+payload/2)*9.81
    KKT = np.block([[M, -Jc.T], [Jc, np.zeros((1, 1))]])
    acc = np.linalg.solve(KKT, np.r_[rhs, 0.])[:2]
    newton_acc = (sum(tau)-(sum(masses)+payload)*9.81)/(sum(masses)+payload)
    assert np.max(abs(acc-newton_acc)) < 1e-12
    return dict(fk_error=fk_error, planar_jacobian_error=jac_error, spatial_jacobian_error=spatial_error,
                mass_from_energy_error=mass_error, gravity_from_energy_error=gravity_error,
                coriolis_from_energy_error=coriolis_error, mechanical_power_error=power_error,
                closed_chain_newton_error=float(np.max(abs(acc-newton_acc))), seed=20261129)


def check_solver_failures():
    phi = lambda q: np.array([q@q-1])
    J = lambda q: 2*q[None, :]
    q, ok, info = project_to_manifold([1.7, 1.2], phi, J)
    assert ok and abs(phi(q)[0]) < 1e-6
    results = {'success':info['reason']}
    for name, seed, options, reason in [
        ('stationary', [0., 0.], {}, 'no_descent_step'),
        ('invalid_seed', [2., 0.], dict(q_min=[-1., -1.], q_max=[1., 1.]), 'invalid_seed'),
        ('invalid_final', [1., 0.], dict(validity_fn=lambda q:False), 'invalid_configuration'),
        ('budget', [1.7, 1.2], dict(max_iters=0), 'max_iterations')]:
        _, success, diag = project_to_manifold(seed, phi, J, **options)
        assert not success and diag['reason'] == reason
        results[name] = diag['reason']
    return results


def check_spatial():
    curve = SpatialCurve()
    report = run(curve=curve)
    linear_mid = (curve.at(0)+curve.at(1))/2
    alternative_metrics = curve.state_metrics(linear_mid)
    actual_metrics = curve.state_metrics(curve.at(.5))
    assert alternative_metrics[0] > 1e-8 and alternative_metrics[1] > 1e-8
    assert max(actual_metrics[:2]) < 1e-8
    first_error, second_error = 0., 0.
    h = 1e-3
    for s in [.13, .37, .61, .86]:
        q, qp, qpp = curve.derivatives(s)
        plus, minus = curve.at(s+h), curve.at(s-h)
        first_error = max(first_error, float(max(abs(qp-(plus-minus)/(2*h)))))
        second_error = max(second_error, float(max(abs(qpp-(plus-2*q+minus)/h**2))))
    assert first_error < 2e-5 and second_error < 2e-4
    # Query order is not a hidden path state.
    other = SpatialCurve()
    for s in [.86, .13, .61, .37]:
        assert np.max(abs(curve.at(s)-other.at(s))) < 1e-12
    failures = {}
    collision_center = (curve.O0@curve.grasps[0])[:3, 3]
    cases = [
        ('unreachable', dict(displacement=(5., 0., 0.)), 'IK_FAILED'),
        ('singular', dict(start=np.tile([0., -np.pi/2, 0., 0., 0., 0.], 2)), 'ILL_CONDITIONED_IK_BRANCH'),
        ('collision', dict(obstacles=[(collision_center, .05)]), 'INVALID_START_COLLISION'),
        ('bad_seed', dict(start=np.full(12, 4.)), 'INVALID_START')]
    for name, kwargs, expected in cases:
        try:
            SpatialCurve(**kwargs)
        except SpatialFailure as error:
            failures[name] = str(error)
            assert str(error) == expected, (name, str(error), expected)
        else:
            raise AssertionError('failure case accepted: '+name)
    # Legal anchor endpoints can hide a collision in their interior.
    # Very thin capsules/sphere isolate this geometric failure, not a hardware model.
    mid = curve.target(.5)[:3, 3]
    edge_curve = SpatialCurve(obstacles=[(mid, .0002)], arm_radius=.0002, object_radius=.0002,
                              safety_distance=.0001)
    assert edge_curve.state_metrics(edge_curve.at(0))[2] >= edge_curve.safety_distance
    assert edge_curve.state_metrics(edge_curve.at(1))[2] >= edge_curve.safety_distance
    assert edge_curve.state_metrics(edge_curve.at(.5))[2] < 0
    try:
        run(curve=edge_curve, write=False)
    except SpatialFailure as error:
        assert str(error) == 'SAMPLED_EDGE_INVALID'
        failures['interior_collision'] = str(error)
    else:
        raise AssertionError('colliding edge accepted')
    return dict(pipeline=report, joint_linear_midpoint_metrics=list(alternative_metrics),
                actual_curve_midpoint_metrics=list(actual_metrics), first_derivative_error=first_error,
                second_derivative_error=second_error, failures=failures)


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--submission':
        print(json.dumps(grade_submission(Path(sys.argv[2]).resolve()), indent=2))
        sys.exit(0)
    if len(sys.argv) != 1:
        raise SystemExit('usage: course_progression_checks.py [--submission learner.py]')
    result = dict(python=sys.version.split()[0], numpy=np.__version__, scipy=scipy.__version__,
                  foundations=check_foundations(), solver=check_solver_failures(), spatial=check_spatial(),
                  learner_trial=False, hardware_test=False)
    path = Path(__file__).parent/'results'/'course_progression_checks.json'
    path.write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps(result, indent=2))
