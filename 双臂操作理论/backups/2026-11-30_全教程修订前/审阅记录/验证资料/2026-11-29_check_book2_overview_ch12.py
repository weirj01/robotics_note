"""Local overview checks, with independent rigid-body and linear examples."""
import importlib.util
import json
from pathlib import Path
import platform
import re
from urllib.parse import unquote
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
spec = importlib.util.spec_from_file_location('delivery', HERE / '2026-11-29_check_course_delivery.py')
delivery = importlib.util.module_from_spec(spec)
spec.loader.exec_module(delivery)
overview = next(ROOT.glob('00_*.md'))
text = overview.read_text(encoding='utf-8-sig')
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
assert section.count('$$') % 2 == 0
assert (section.count('$') - 2*section.count('$$')) % 2 == 0
assert len(re.findall(r'^# ', text, re.M)) == 1

def transform(angle, position):
    c, s = np.cos(angle), np.sin(angle)
    t = np.eye(4)
    t[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    t[:3, 3] = position
    return t

cl, cr = transform(.2, [-.3, 0, 0]), transform(-.4, [.3, 0, 0])
relative = np.linalg.inv(cl) @ cr
errors = {'fixed_relative_pose': 0., 'object_velocity_consistency': 0., 'projection_constraint': 0., 'feedback_target': 0.}
for angle in [0., .4, 1.2]:
    obj = transform(angle, [.8, .1, .5])
    tl, tr = obj @ cl, obj @ cr
    errors['fixed_relative_pose'] = max(errors['fixed_relative_pose'], float(np.linalg.norm(np.linalg.inv(tl) @ tr - relative)))
    vo, w = np.array([.02, -.03, .01]), np.array([0., 0., .5])
    rl, rr = tl[:3, 3] - obj[:3, 3], tr[:3, 3] - obj[:3, 3]
    vl, vr = vo + np.cross(w, rl), vo + np.cross(w, rr)
    assert np.linalg.norm(vl-vr) > .2
    errors['object_velocity_consistency'] = max(errors['object_velocity_consistency'], float(np.linalg.norm((vl-np.cross(w, rl))-(vr-np.cross(w, rr)))))
rng = np.random.default_rng(20261129)
for _ in range(25):
    j, raw, phi = rng.normal(size=(6, 14)), rng.normal(size=14), rng.normal(size=6)
    pinv = np.linalg.pinv(j)
    projection = np.eye(14)-pinv@j
    projected = projection@raw
    corrected = -pinv@(2*phi)+projected
    errors['projection_constraint'] = max(errors['projection_constraint'], float(np.linalg.norm(j@projected)))
    errors['feedback_target'] = max(errors['feedback_target'], float(np.linalg.norm(j@corrected+2*phi)))
assert max(errors.values()) < 1e-10, errors
report = {'status': 'passed', 'python': platform.python_version(), 'numpy': np.__version__, 'seed': 20261129,
          'local_links_checked': links, 'chapter_count': 5, 'tolerance': 1e-10, 'errors': errors,
          'scope': 'overview references, rigid-body and linear properties; no full course or learner acceptance'}
(HERE / '2026-11-29_第二册总览第1至2章核对.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
print(json.dumps(report, ensure_ascii=False))
