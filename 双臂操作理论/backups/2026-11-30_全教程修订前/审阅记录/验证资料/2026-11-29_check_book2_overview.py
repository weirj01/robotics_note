"""Targeted static and independent algebra checks for the book-II overview."""
import importlib.util
import json
from pathlib import Path
import platform
import re
from urllib.parse import unquote
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
overview = next(ROOT.glob('00_*.md'))
text = overview.read_text(encoding='utf-8-sig')
spec = importlib.util.spec_from_file_location('delivery', HERE / '2026-11-29_check_course_delivery.py')
delivery = importlib.util.module_from_spec(spec)
spec.loader.exec_module(delivery)
links = 0
for href in re.findall(r'!?\[[^\]]*\]\(([^)\s]+)\)', delivery.without_code(text)):
    href = unquote(href)
    if re.match(r'\w+://|mailto:', href):
        continue
    name, _, fragment = href.partition('#')
    target = overview.parent / name if name else overview
    assert target.exists(), href
    if fragment and target.suffix == '.md':
        assert fragment in delivery.anchors(target.read_text(encoding='utf-8-sig')), href
    links += 1
section = text.split('<a id="book2-overview"></a>')[1].split('<a id="book3-overview"></a>')[0]
assert len(re.findall(r'^### ', section, re.M)) == 5
assert len(re.findall(r'^# ', text, re.M)) == 1
assert section.count('$$') % 2 == 0
assert (section.count('$') - 2 * section.count('$$')) % 2 == 0

rng = np.random.default_rng(20261129)
errors = dict(velocity_constraint=0., correction_vs_kkt=0., power=0., torque=0., reachable_direction=0.)
for _ in range(25):
    j = rng.normal(size=(6, 14))
    raw, phi = rng.normal(size=14), rng.normal(size=6)
    projected = (np.eye(14) - np.linalg.pinv(j) @ j) @ raw
    errors['velocity_constraint'] = max(errors['velocity_constraint'], float(np.linalg.norm(j @ projected)))
    correction = -np.linalg.pinv(j) @ phi
    kkt = np.block([[np.eye(14), j.T], [j, np.zeros((6, 6))]])
    direct = np.linalg.solve(kkt, np.r_[np.zeros(14), -phi])[:14]
    errors['correction_vs_kkt'] = max(errors['correction_vs_kkt'], float(np.linalg.norm(correction - direct)))
    # Construct point shifts independently using w cross r.
    a = []
    for r in rng.normal(size=(2, 3)):
        columns = []
        for basis in np.eye(6):
            columns.append(np.r_[basis[:3] + np.cross(basis[3:], r), basis[3:]])
        a.append(np.column_stack(columns))
    al, ar = a
    s = np.block([[.5*np.linalg.inv(al), .5*np.linalg.inv(ar)], [-np.linalg.inv(al), np.linalg.inv(ar)]])
    vg, fg = rng.normal(size=12), rng.normal(size=12)
    vc, fc = s @ vg, np.linalg.solve(s.T, fg)
    errors['power'] = max(errors['power'], abs(float(fg @ vg - fc @ vc)))
    jl, jr = rng.normal(size=(6, 7)), rng.normal(size=(6, 7))
    jaug = np.block([[jl, np.zeros((6, 7))], [np.zeros((6, 7)), jr]])
    jc = s @ jaug
    errors['torque'] = max(errors['torque'], float(np.linalg.norm(jaug.T @ fg - jc.T @ fc)))
    # A rank-deficient effective map has a reachable X direction and lost Y.
    eff = np.array([[2., 0., 0.], [0., 0., 0.]])
    remainder = np.eye(2) - eff @ np.linalg.pinv(eff)
    errors['reachable_direction'] = max(errors['reachable_direction'], float(np.linalg.norm(remainder @ [1., 0.])))
    assert np.linalg.norm(remainder @ [0., 1.]) == 1.
assert max(errors.values()) < 1e-10, errors
report = {'status': 'passed', 'python': platform.python_version(), 'numpy': np.__version__,
          'seed': 20261129, 'random_trials': 25, 'tolerance': 1e-10,
          'local_links_checked': links, 'chapter_count': 5, 'algebra_max_errors': errors,
          'scope': 'overview static checks and independent small-matrix properties; no full implementation or human trial',
          'command': 'C:/Python312/python.exe -B -X utf8 <this script>'}
(HERE / '2026-11-29_第二册总览核对.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print(json.dumps(report, ensure_ascii=False))
