"""Atlas/TB teaching traversal with an explicit, coordinate-preserving edge.

2026-11-30 addition: NOT executed during the editing session.
Smooth regular constraints in additive Euclidean coordinates. Returned edges
have finite-sample checks only. This is a local teaching traversal, not a
complete OMPL Atlas/TangentBundle implementation or a global planner.
"""
from dataclasses import dataclass, field
import numpy as np
from closed_chain_manifold import tangent_basis


@dataclass
class Chart:
    center: np.ndarray
    Z: np.ndarray
    phi: object
    jac: object
    radius: float = .35
    correction_limit: float = .08
    angle_limit: float = np.pi/4
    tolerance: float = 1e-10
    inverse_calls: int = 0

    @classmethod
    def at(cls, center, phi, jac, reference_basis=None, **settings):
        center = np.asarray(center, float).copy()
        e, J = np.atleast_1d(phi(center)), np.asarray(jac(center))
        if not np.all(np.isfinite(e)) or np.linalg.norm(e, np.inf) > settings.get('tolerance', 1e-10):
            raise ValueError('chart center is not feasible')
        Z, rank = tangent_basis(J)
        if rank != e.size or Z.shape[1] == 0:
            raise ValueError('regular positive-dimensional chart required')
        if reference_basis is not None:
            if Z.shape != reference_basis.shape:
                raise ValueError('tangent dimension changed')
            U, _, Vt = np.linalg.svd(Z.T@reference_basis)
            Z = Z@(U@Vt)
        return cls(center, Z, phi, jac, **settings)

    def coordinates(self, q):
        return self.Z.T@(np.asarray(q)-self.center)

    def inverse(self, u, max_iters=30):
        """Solve [phi(q); Z.T(q-center)-u]=0; no radial replacement."""
        self.inverse_calls += 1
        u = np.asarray(u, float)
        if u.shape != (self.Z.shape[1],) or np.linalg.norm(u) > self.radius+1e-12:
            raise ValueError('outside chart parameter domain')
        prediction = self.center+self.Z@u
        q = prediction.copy()
        for _ in range(max_iters):
            e = np.r_[self.phi(q), self.coordinates(q)-u]
            if not np.all(np.isfinite(e)):
                raise ValueError('nonfinite chart residual')
            if np.linalg.norm(e, np.inf) <= self.tolerance:
                Zq, rank = tangent_basis(self.jac(q))
                if rank != np.atleast_1d(self.phi(q)).size or Zq.shape != self.Z.shape:
                    raise ValueError('constraint rank changed')
                singular = np.linalg.svd(self.Z.T@Zq, compute_uv=False)
                angle = np.arccos(np.clip(singular.min(), -1., 1.))
                if np.linalg.norm(q-prediction) > self.correction_limit or angle > self.angle_limit:
                    raise ValueError('chart approximation domain exceeded')
                return q.copy()
            matrix = np.vstack([self.jac(q), self.Z.T])
            try:
                d = np.linalg.solve(matrix, -e)
            except np.linalg.LinAlgError as exc:
                raise ValueError('singular chart inverse') from exc
            for j in range(15):
                trial = q+2.**(-j)*d
                et = np.r_[self.phi(trial), self.coordinates(trial)-u]
                if np.all(np.isfinite(et)) and np.linalg.norm(et) < np.linalg.norm(e):
                    q = trial; break
            else:
                raise ValueError('chart inverse made no progress')
        raise ValueError('chart inverse budget exhausted')


@dataclass
class ChartSegment:
    chart: Chart
    u0: np.ndarray
    u1: np.ndarray

    def at(self, t):
        if not 0. <= t <= 1.:
            raise ValueError('segment progress outside [0,1]')
        return self.chart.inverse((1.-t)*self.u0+t*self.u1)


@dataclass
class ChartEdge:
    segments: list
    validation: str = 'unknown'
    diagnostics: dict = field(default_factory=dict)

    def at(self, s):
        """Evaluate the same saved chart-coordinate curve, in any query order."""
        if not self.segments or not 0. <= s <= 1.:
            raise ValueError('nonempty edge and progress in [0,1] required')
        z = s*len(self.segments)
        index = min(int(z), len(self.segments)-1)
        return self.segments[index].at(z-index)

    def validate(self, state_valid, samples_per_segment=16):
        if samples_per_segment < 2:
            raise ValueError('at least two samples per segment required')
        previous_end = None
        for segment in self.segments:
            try:
                points = [segment.at(t) for t in np.linspace(0., 1., samples_per_segment)]
            except (ValueError, np.linalg.LinAlgError) as exc:
                self.validation = 'failed'
                self.diagnostics['reason'] = str(exc)
                return False
            if previous_end is not None and np.linalg.norm(points[0]-previous_end) > 1e-8:
                self.validation = 'failed'
                self.diagnostics['reason'] = 'chart junction mismatch'
                return False
            for q in points:
                if (np.linalg.norm(segment.chart.phi(q), np.inf) > segment.chart.tolerance
                        or not bool(state_valid(q))):
                    self.validation = 'failed'
                    self.diagnostics['reason'] = 'invalid reconstructed state'
                    return False
            previous_end = points[-1]
        self.validation = 'sampled_pass'
        self.diagnostics['samples_per_segment'] = samples_per_segment
        return True


def chart_traverse(start, phi, jac, state_valid, *, lazy=False, steps=20,
                   step_size=.08, direction=None, radius=.35,
                   correction_limit=.08, angle_limit=np.pi/4,
                   lazy_threshold=.01, samples_per_segment=16):
    """Atlas when lazy=False, TB-style delayed exploration when lazy=True.

    A direction is expressed in the current aligned chart coordinates.
    The TB internal predictions may violate phi=0. Every saved segment,
    including those predictions, is reconstructed with its original chart
    coordinates before an edge can be returned to the teaching search tree.
    """
    if (steps <= 0 or min(step_size, radius, correction_limit, lazy_threshold) <= 0
            or step_size >= .8*radius or not 0 < angle_limit < np.pi/2):
        raise ValueError('positive budgets and a small step within the chart required')
    settings = dict(radius=radius, correction_limit=correction_limit, angle_limit=angle_limit)
    try:
        chart = Chart.at(start, phi, jac, **settings)
    except (ValueError, np.linalg.LinAlgError) as exc:
        return None, dict(reason=str(exc), validation='failed')
    if not state_valid(np.asarray(start, float)):
        return None, dict(reason='invalid_start', validation='failed')
    charts, segments, predictions, neighbors = [chart], [], [], []
    u = np.zeros(chart.Z.shape[1])
    d = np.ones_like(u) if direction is None else np.asarray(direction, float)
    if d.shape != u.shape or not np.all(np.isfinite(d)) or np.linalg.norm(d) == 0:
        raise ValueError('nonzero local direction with the chart dimension required')
    d = d/np.linalg.norm(d)
    try:
        for k in range(steps):
            unext = u+step_size*d
            prediction = chart.center+chart.Z@unext
            estimate = np.linalg.norm(np.linalg.pinv(jac(chart.center))@phi(prediction))
            flush = (not lazy or estimate >= lazy_threshold
                     or np.linalg.norm(unext)+step_size >= .8*radius or k == steps-1)
            q = chart.inverse(unext) if flush else prediction
            predictions.append(q.copy())
            segments.append(ChartSegment(chart, u.copy(), unext.copy()))
            boundary = (np.linalg.norm(unext)+step_size >= .8*radius
                        or (lazy and estimate >= lazy_threshold))
            if boundary and k < steps-1:
                # q was corrected because boundary also implies flush.
                new = Chart.at(q, phi, jac, reference_basis=chart.Z, **settings)
                neighbors.append((len(charts)-1, len(charts)))
                charts.append(new); chart = new
                u = np.zeros_like(u)
            else:
                u = unext
    except (ValueError, np.linalg.LinAlgError) as exc:
        return None, dict(reason=str(exc), validation='failed')
    traversal_calls = sum(c.inverse_calls for c in charts)
    edge = ChartEdge(segments)
    if not edge.validate(state_valid, samples_per_segment):
        return None, dict(reason=edge.diagnostics.get('reason'), validation='failed')
    info = dict(validation=edge.validation, charts=len(charts), chart_neighbors=neighbors,
                traversal_inverse_calls=traversal_calls,
                reconstruction_inverse_calls=sum(c.inverse_calls for c in charts)-traversal_calls,
                internal_predictions=np.asarray(predictions), reason='converged_local_walk')
    edge.diagnostics.update({k:v for k,v in info.items() if k != 'internal_predictions'})
    return edge, info
