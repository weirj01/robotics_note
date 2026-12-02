"""Limited 6-D fixed-grasp migration: actual curve -> scene checks -> timing.

This is a local prescribed-pose path, not a global obstacle-avoidance planner.
Collision model: arm-link capsules and a rigid capsule between the TCPs against
static spheres. No self/inter-arm collision, dynamics or hardware validation.
All collision and derivative-envelope evidence is finite-sample evidence.
"""

from pathlib import Path
import json
import sys
import numpy as np
import scipy
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from math_foundations_models import serial_fk
from closed_chain_spatial_model import AXES, LINKS, pair
from closed_chain_spatial_core import ClosedChain, inv_se3, log_se3

Q0 = np.tile([.2, -.45, .8, .3, -.6, .25], 2)
BASES = (np.array([-.3, 0., 0.]), np.array([.3, 0., 0.]))


class SpatialFailure(ValueError):
    """Failure candidate is diagnostic only; no executable partial trajectory."""


def segment_sphere_distance(a, b, center, sphere_radius, capsule_radius):
    d = b-a
    alpha = np.clip((center-a)@d/(d@d), 0., 1.) if d@d > 1e-24 else 0.
    return float(np.linalg.norm(a+alpha*d-center)-sphere_radius-capsule_radius)


class SpatialCurve:
    """Deterministic local numerical-IK curve with fixed continuation anchors.

    Every query is seeded from a fixed preceding anchor, never from the last
    queried state. Arbitrary query order therefore does not redefine the path.
    IK may fail or change branch on larger motions; those are rejected.
    """

    def __init__(self, displacement=(.005, .004, .006), rotvec=(.010, .010, .015),
                 *, start=None, obstacles=None, arm_radius=.008, object_radius=.035,
                 safety_distance=.015):
        self.q0 = Q0.copy() if start is None else np.asarray(start, float).copy()
        if self.q0.shape != (12,) or not np.all(np.isfinite(self.q0)) or np.any(abs(self.q0) > np.pi):
            raise SpatialFailure('INVALID_START')
        self.dp, self.rv = np.asarray(displacement, float), np.asarray(rotvec, float)
        if (self.dp.shape != (3,) or self.rv.shape != (3,)
                or not np.all(np.isfinite(np.r_[self.dp, self.rv])) or np.linalg.norm(self.rv) >= np.pi):
            raise SpatialFailure('INVALID_TARGET')
        if not np.all(np.isfinite([arm_radius, object_radius, safety_distance])) or min(arm_radius, object_radius, safety_distance) < 0:
            raise SpatialFailure('INVALID_GEOMETRY')
        self.arm_radius, self.object_radius = arm_radius, object_radius
        self.safety_distance = safety_distance
        (L, _), (R, _) = pair(self.q0)
        self.O0 = np.eye(4)
        self.O0[:3, 3] = (L[:3, 3]+R[:3, 3])/2
        self.grasps = (inv_se3(self.O0)@L, inv_se3(self.O0)@R)
        self.chain = ClosedChain(*self.grasps)
        default_center = self.O0[:3, 3]+np.array([0., 0., .20])
        self.obstacles = [(default_center, .03)] if obstacles is None else [
            (np.asarray(center, float), float(radius)) for center, radius in obstacles]
        if any(c.shape != (3,) or not np.all(np.isfinite(c)) or not np.isfinite(r) or r <= 0
               for c, r in self.obstacles):
            raise SpatialFailure('INVALID_GEOMETRY')
        self._assert_regular(self.q0)
        if self.state_metrics(self.q0)[2] < self.safety_distance:
            raise SpatialFailure('INVALID_START_COLLISION')
        self.grid = np.linspace(0., 1., 21)
        anchors = [self.q0.copy()]
        for s in self.grid[1:]:
            anchors.append(self._solve(s, anchors[-1]))
        self.anchors = np.asarray(anchors)
        self._cache = {float(s): q.copy() for s, q in zip(self.grid, self.anchors)}

    def target(self, s):
        T = self.O0.copy()
        T[:3, 3] += s*self.dp
        T[:3, :3] = self.O0[:3, :3]@Rotation.from_rotvec(s*self.rv).as_matrix()
        return T

    @staticmethod
    def _assert_regular(q):
        for _, J in pair(q):
            if np.linalg.svd(J, compute_uv=False)[-1] < 1e-5:
                raise SpatialFailure('ILL_CONDITIONED_IK_BRANCH')

    def _solve(self, s, seed):
        target = self.target(s)
        parts = []
        for i, (base, grasp) in enumerate(zip(BASES, self.grasps)):
            goal = target@grasp
            def residual(v):
                T = serial_fk(v, base, AXES, LINKS)[0]
                return log_se3(inv_se3(goal)@T)
            sol = least_squares(residual, seed[6*i:6*i+6], bounds=(-np.pi, np.pi),
                                xtol=1e-12, ftol=1e-12, gtol=1e-12, max_nfev=60)
            if not sol.success or np.linalg.norm(residual(sol.x)) > 1e-9:
                raise SpatialFailure('IK_FAILED')
            parts.append(sol.x)
        q = np.concatenate(parts)
        if np.linalg.norm(q-seed) > .25:
            raise SpatialFailure('JOINT_BRANCH_JUMP')
        self._assert_regular(q)
        return q

    def at(self, s):
        s = float(s)
        if not np.isfinite(s) or not 0 <= s <= 1:
            raise SpatialFailure('INVALID_PROGRESS')
        if s not in self._cache:
            index = max(0, np.searchsorted(self.grid, s, side='right')-1)
            self._cache[s] = self._solve(s, self.anchors[index])
        return self._cache[s].copy()

    def derivatives(self, s):
        q = self.at(s)
        O = self.target(s)
        omega = self.O0[:3, :3]@self.rv
        first, second = [], []
        for i, (base, grasp) in enumerate(zip(BASES, self.grasps)):
            qi = q[6*i:6*i+6]
            _, J = serial_fk(qi, base, AXES, LINKS)
            r = O[:3, :3]@grasp[:3, 3]
            v = np.r_[self.dp+np.cross(omega, r), omega]
            vp = np.r_[np.cross(omega, np.cross(omega, r)), np.zeros(3)]
            qp = np.linalg.solve(J, v)
            # Directional derivative with respect to geometric progress s.
            eps = 1e-5
            Jplus = serial_fk(qi+eps*qp, base, AXES, LINKS)[1]
            Jminus = serial_fk(qi-eps*qp, base, AXES, LINKS)[1]
            qpp = np.linalg.solve(J, vp-(Jplus-Jminus)@qp/(2*eps))
            first.append(qp)
            second.append(qpp)
        return q, np.concatenate(first), np.concatenate(second)

    def state_metrics(self, q):
        """Physical closure translation/rotation and modeled scene clearance."""
        if np.asarray(q).shape != (12,) or not np.all(np.isfinite(q)) or np.any(abs(q) > np.pi):
            raise SpatialFailure('INVALID_STATE')
        body_segments, transforms = [], []
        for i, base in enumerate(BASES):
            T, _, points = serial_fk(q[6*i:6*i+6], base, AXES, LINKS, return_points=True)
            transforms.append(T)
            body_segments.extend((a, b, self.arm_radius) for a, b in zip(points[:-1], points[1:]))
        L, R = transforms
        body_segments.append((L[:3, 3], R[:3, 3], self.object_radius))
        E = inv_se3(self.chain.target)@inv_se3(L)@R
        ep = float(np.linalg.norm(E[:3, 3]))
        er = float(np.linalg.norm(Rotation.from_matrix(E[:3, :3]).as_rotvec()))
        clearance = min((segment_sphere_distance(a, b, c, r, body_radius)
                         for a, b, body_radius in body_segments for c, r in self.obstacles), default=np.inf)
        return ep, er, clearance


def run(*, curve=None, write=True):
    curve = SpatialCurve() if curve is None else curve
    geometry_s = np.linspace(0., 1., 81)
    derivatives = [curve.derivatives(s) for s in geometry_s]
    M1 = np.max(abs(np.asarray([v[1] for v in derivatives])), axis=0)
    M2 = np.max(abs(np.asarray([v[2] for v in derivatives])), axis=0)
    vmax, amax = np.full(12, .6), np.full(12, 1.2)
    T = 1.05*max(.05, np.max(15*M1/(8*vmax)),
                np.sqrt(np.max(((15/8)**2*M2+10*M1/np.sqrt(3))/amax)))
    for _ in range(5):
        t = np.linspace(0., T, 201)
        r = t/T
        s = 10*r**3-15*r**4+6*r**5
        s = np.clip(s, 0., 1.)
        sd = (30*r**2-60*r**3+30*r**4)/T
        sdd = (60*r-180*r**2+120*r**3)/T**2
        data = [curve.derivatives(x) for x in s]
        q, qp, qpp = (np.asarray([v[k] for v in data]) for k in range(3))
        qd = qp*sd[:, None]
        qdd = qpp*sd[:, None]**2+qp*sdd[:, None]
        Uv, Ua = float(np.max(abs(qd)/vmax)), float(np.max(abs(qdd)/amax))
        if max(Uv, Ua) <= 1:
            break
        T *= 1.02*max(Uv, np.sqrt(Ua))
    else:
        raise SpatialFailure('TIMING_VALIDATION_FAILED')
    # Union of geometry and timed samples, not just the anchor endpoints.
    checks = np.asarray([curve.state_metrics(v[0]) for v in derivatives]+[curve.state_metrics(v) for v in q])
    max_ep, max_er, clearance = float(max(checks[:, 0])), float(max(checks[:, 1])), float(min(checks[:, 2]))
    if max_ep > 1e-8 or max_er > 1e-8 or clearance < curve.safety_distance:
        raise SpatialFailure('SAMPLED_EDGE_INVALID')
    report = dict(status='sampled_pass', model='synthetic_6R_fixed_grasp', duration_s=float(T),
                  joint_count=12, closure_dimension=6, sample_count=len(t), anchor_count=len(curve.grid),
                  envelope_samples=len(geometry_s), max_translation_m=max_ep, max_rotation_rad=max_er,
                  min_modeled_clearance_m=clearance, max_velocity_utilization=Uv,
                  max_acceleration_utilization=Ua, continuous_collision_certified=False,
                  torque_utilization=None, actual_sync_error_ms=None,
                  scope='local prescribed SE3 path; scene spheres only; no self/inter-arm collision',
                  python=sys.version.split()[0], numpy=np.__version__, scipy=scipy.__version__,
                  tolerances=dict(translation_m=1e-8, rotation_rad=1e-8, clearance_m=curve.safety_distance, utilization=1.),
                  inputs=dict(q0=curve.q0.tolist(), displacement=curve.dp.tolist(), rotvec=curve.rv.tolist(),
                              arm_radius=curve.arm_radius, object_radius=curve.object_radius,
                              safety_distance=curve.safety_distance, singular_value_threshold=1e-5,
                              obstacles=[dict(center=c.tolist(), radius=r) for c, r in curve.obstacles]))
    if write:
        out = Path(__file__).parent/'results'
        out.mkdir(exist_ok=True)
        (out/'03_spatial_pipeline.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
        np.savez(out/'03_spatial_pipeline.npz', t=t, s=s, q=q, qd=qd, qdd=qdd,
                 anchors=curve.anchors, anchor_s=curve.grid, vmax=vmax, amax=amax,
                 O0=curve.O0, CL=curve.grasps[0], CR=curve.grasps[1],
                 displacement=curve.dp, rotvec=curve.rv, axes=AXES, links=LINKS)
    return report


if __name__ == '__main__':
    print(json.dumps(run(), indent=2))
