"""Independent checks of revised general relations, references and scope.

Does not import/run teaching modules or recalculate their worked examples.
Run from any directory: python -X utf8 <this file>.
"""
from pathlib import Path
import hashlib
import json
import platform
import re
import sys
import unicodedata
from urllib.parse import unquote
import xml.etree.ElementTree as ET
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
OUT = HERE / '2026-11-29_修订复验'
SEED = 20261129
ATOL = 1e-10  # Dimensionless algebraic identities in well-conditioned matrices.
rng = np.random.default_rng(SEED)


def norm(x):
    return float(np.linalg.norm(x))


def null_basis(a):
    _, s, vt = np.linalg.svd(a, full_matrices=True)
    rank = int(np.sum(s > 1e-12 * max(1., s[0])))
    return vt[rank:].T


def math_checks():
    metrics = {'load_closure': 0., 'load_orthogonality': 0., 'load_norm_identity': 0.,
               'weighted_qp_kkt_difference': 0., 'weighted_qp_stationarity': 0.,
               'unweighted_minimum_increment': 0.}
    false_equivalence = []
    for _ in range(30):
        # R04: decompose an independently generated exact load, rather than
        # constructing the result from the very pseudoinverse formula at issue.
        g = rng.normal(size=(6, 12))
        load = rng.normal(size=12)
        target = g @ load
        particular = np.linalg.lstsq(g, target, rcond=None)[0]
        internal = load - particular
        metrics['load_closure'] = max(metrics['load_closure'], norm(g @ internal))
        metrics['load_orthogonality'] = max(metrics['load_orthogonality'], abs(float(particular @ internal)))
        metrics['load_norm_identity'] = max(metrics['load_norm_identity'], abs(norm(load)**2-norm(particular)**2-norm(internal)**2))
        assert norm(load) > norm(particular) + 1e-8

        # R06: full-space KKT is an independent solution path from null-space
        # elimination. Positive regularization guarantees a unique solution.
        a = rng.normal(size=(3, 8))
        b = rng.normal(size=3)
        j = rng.normal(size=(5, 8))
        err = rng.normal(size=5)
        w0 = rng.normal(size=(5, 5))
        w = w0.T @ w0 + np.eye(5)
        damping = .35
        z = null_basis(a)
        dc = np.linalg.lstsq(a, b, rcond=None)[0]
        r = err + j @ dc
        y = np.linalg.solve(z.T @ j.T @ w @ j @ z + damping**2*np.eye(z.shape[1]), -z.T @ j.T @ w @ r)
        dq = dc + z @ y
        hessian = j.T @ w @ j + damping**2*np.eye(8)
        kkt = np.block([[hessian, a.T], [a, np.zeros((3, 3))]])
        direct = np.linalg.solve(kkt, np.r_[-j.T @ w @ err, b])[:8]
        metrics['weighted_qp_kkt_difference'] = max(metrics['weighted_qp_kkt_difference'], norm(dq-direct))
        metrics['weighted_qp_stationarity'] = max(metrics['weighted_qp_stationarity'], norm(z.T @ (j.T @ w @ (j @ dq+err)+damping**2*dq)))
        assert norm(a @ dq-b) < ATOL

        n = z @ z.T
        plain = dc + n @ np.linalg.pinv(j @ n) @ (-err-j @ dc)
        plain_by_basis = dc + z @ np.linalg.lstsq(j @ z, -r, rcond=None)[0]
        metrics['unweighted_minimum_increment'] = max(metrics['unweighted_minimum_increment'], norm(plain-plain_by_basis))
        false_equivalence.append(norm(z.T @ (j.T @ w @ (j @ plain+err)+damping**2*plain)))
    for key, value in metrics.items():
        assert value < ATOL, (key, value)
    # A legal equality-feasible input exposes why retaining W/lambda matters.
    assert min(false_equivalence) > 1e-5
    metrics['ordinary_formula_weighted_stationarity_min'] = min(false_equivalence)

    # Zero-dimensional null space and infeasible linear closure boundaries.
    square = rng.normal(size=(3, 3))
    assert null_basis(square).shape == (3, 0)
    inconsistent = np.array([[1., 0.], [1., 0.]])
    rhs = np.array([0., 1.])
    metrics['infeasible_closure_residual'] = norm(inconsistent @ np.linalg.lstsq(inconsistent, rhs, rcond=None)[0] - rhs)
    assert metrics['infeasible_closure_residual'] > .1

    # R05: eliminate position instead to derive the characteristic polynomial;
    # compare the step bound to eigenvalues below/at/above its boundary.
    stable_radii, unstable_radii, boundary_error = [], [], 0.
    for _ in range(40):
        m, d, k = np.exp(rng.uniform(-1., 2., size=3))
        limit = 4*m/(d+np.sqrt(d*d+4*k*m))
        for ratio in [.7, 1., 1.3]:
            step = ratio*limit
            state = np.array([[1-k*step**2/m, step*(1-d*step/m)], [-k*step/m, 1-d*step/m]])
            radius = float(np.max(np.abs(np.linalg.eigvals(state))))
            trace, det = 2-d*step/m-k*step**2/m, 1-d*step/m
            assert abs(np.trace(state)-trace) < ATOL
            assert abs(np.linalg.det(state)-det) < ATOL
            if ratio < 1:
                assert radius < 1-1e-8
                stable_radii.append(radius)
            elif ratio > 1:
                assert radius > 1+1e-8
                unstable_radii.append(radius)
            else:
                boundary_error = max(boundary_error, abs(radius-1))
    assert boundary_error < ATOL
    metrics.update(stable_spectral_radius_max=max(stable_radii),
                   unstable_spectral_radius_min=min(unstable_radii),
                   boundary_spectral_radius_error=boundary_error)
    return metrics


def resource_checks():
    baseline = json.loads((HERE/'2026-11-29_revision_baseline.json').read_text(encoding='utf-8'))
    for entry in baseline['documents']:
        content = (ROOT/entry['path']).read_text(encoding='utf-8-sig')
        blocks = re.findall(r'^```[^\n]*\n.*?^```', content, re.M|re.S)
        assert blocks == entry['code_blocks'], entry['path']
    for name, old_hash in baseline['practice_files'].items():
        assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest() == old_hash, name
    files = [ROOT/entry['path'] for entry in baseline['documents']]
    cache = {}

    def anchors(p):
        if p not in cache:
            values, seen, code = set(), {}, False
            for line in p.read_text(encoding='utf-8-sig').splitlines():
                if line.startswith('```'):
                    code = not code
                if code:
                    continue
                values.update(re.findall(r'<a\s+(?:id|name)="([^"]+)"', line))
                match = re.match(r'^#{1,6}\s+(.+)', line)
                if match:
                    text = re.sub(r'<[^>]*>', '', match.group(1).strip().lower())
                    text = ''.join(c for c in text if c in '-_ ' or unicodedata.category(c)[0] in 'LNM').replace(' ', '-')
                    index = seen.get(text, 0)
                    seen[text] = index+1
                    values.add(text if not index else f'{text}-{index}')
            cache[p] = values
        return cache[p]

    count, images = 0, set()
    for p in files:
        text = p.read_text(encoding='utf-8-sig')
        text = re.sub(r'^```[^\n]*\n.*?^```', '', text, flags=re.M|re.S)
        assert len(re.findall(r'^# ', text, re.M)) == 1
        for target in re.findall(r'!?\[[^\]]*\]\(([^)\s]+)\)', text):
            if re.match(r'\w+://', target):
                continue
            name, _, frag = unquote(target).partition('#')
            dest = (p.parent/name).resolve() if name else p.resolve()
            assert dest.exists(), (p.name, target)
            if frag and dest.suffix == '.md':
                assert frag in anchors(dest), (p.name, target)
            if dest.suffix == '.svg':
                images.add(dest)
            count += 1
    for p in images:
        ET.parse(p)

    flow = ET.parse(ROOT/'assets/figures/02_cooperative_kinematics/20_solver.svg').getroot()
    edges = {(x.get('data-from'), x.get('data-to')) for x in flow.iter() if x.get('data-from')}
    paths = {
        'initially_converged': ['seed','residual','converged','valid','success'],
        'multiple_updates': ['seed','residual','converged','budget','update','residual','converged','valid','success'],
        'no_descent': ['seed','residual','converged','budget','update','failure'],
        'budget_exhausted': ['seed','residual','converged','budget','failure'],
        'invalid_final_state': ['seed','residual','converged','valid','failure'],
        'invalid_seed': ['seed','failure'],
        'nonfinite_residual': ['seed','residual','failure']}
    for scenario, nodes in paths.items():
        assert all((a,b) in edges for a,b in zip(nodes, nodes[1:])), scenario
    return {'local_reference_count':count, 'missing_targets':0, 'anchor_candidate_mismatches':0,
            'parseable_svg_count':len(images), 'inline_code_blocks_unchanged':True,
            'practice_files_unchanged':len(baseline['practice_files']), 'flow_paths_checked':list(paths),
            'post_revision_hashes':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in files}}


if __name__ == '__main__':
    OUT.mkdir(exist_ok=True)
    result = {'date':'2026-11-29', 'seed':SEED, 'algebra_atol':ATOL,
              'python':sys.version.split()[0], 'numpy':np.__version__, 'platform':platform.system(),
              'scope':'Revised general relations only; no teaching examples or code audit.',
              'math':math_checks(), 'resources':resource_checks()}
    (OUT/'verification.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n',encoding='utf-8')
    print(json.dumps(result, ensure_ascii=False, indent=2))
