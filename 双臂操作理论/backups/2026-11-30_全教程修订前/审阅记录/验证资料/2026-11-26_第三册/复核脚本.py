"""第三册新规范复核；在临时副本中运行示例，不修改教学正文或活动结果。"""
from pathlib import Path
import ast
import hashlib
import importlib.metadata
import inspect
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

os.environ['OPENBLAS_NUM_THREADS'] = '1'
import numpy as np

COURSE = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent
BOOK = COURSE / '03_双臂闭链运动规划.md'
result = {
    'environment': {'python': sys.version, 'numpy': importlib.metadata.version('numpy'),
                    'scipy': importlib.metadata.version('scipy'), 'OPENBLAS_NUM_THREADS': '1'},
    'seed': 20261126,
    'snapshot_sha256': {},
    'checks': {},
    'limits': ['原文按5个页段抽查，不是204页逐项全量内容验收',
               'SVG仅XML与文字检查，未做实际渲染验收',
               'HTML脚本回调检查另列，不等于真实浏览器操作',
               '没有真实URDF、OMPL/MoveIt2编译、机器人执行或新读者试学'],
}
for f in [BOOK, COURSE/'技术教程文档写作规范.md', *sorted((COURSE/'practice').glob('closed_chain*.py'))]:
    result['snapshot_sha256'][str(f.relative_to(COURSE))] = hashlib.sha256(f.read_bytes()).hexdigest()

body = BOOK.read_text()
links = re.findall(r'\]\(([^\s)]+)\)', re.sub(r'```.*?```', '', body, flags=re.S))
errors = []
for u in links:
    if u.startswith(('http:', 'https:')):
        continue
    path, _, anchor = u.partition('#')
    target = BOOK.parent/path if path else BOOK
    if not target.exists():
        errors.append(u)
    elif anchor and target.suffix in {'.md', '.html'}:
        s = target.read_text()
        ids = re.findall(r'id=[\"\']([^\"\']+)', s)
        ids += re.findall(r"demo\('([^']+)'", s)
        if anchor not in ids:
            errors.append(u)
figures = sorted((COURSE/'assets/figures/03_closed_chain_planning').glob('*.svg'))
for f in figures:
    ET.parse(f)
for f in (COURSE/'practice').glob('closed_chain*.py'):
    ast.parse(f.read_text())
coverage = (COURSE/'assets/03_教学覆盖核对.md').read_text()
coverage_rows = re.findall(r'^\| \[\d+\].*$', coverage, flags=re.M)
result['checks']['static'] = {
    'book_markdown_urls': len(links), 'broken_local_links_or_explicit_anchors': errors,
    'svg_xml_count': len(figures), 'chapter_map_count': len(list((figures[0].parent).glob('map_ch*.svg'))),
    'coverage_source_heading_rows': len(coverage_rows),
    'coverage_generic_handling_rows': sum('保留/合并重组（章节定位）' in x for x in coverage_rows),
    'missing_claimed_proof': '证明见附录 A' in body and '## 附录 A：核心公式索引与前置知识' in body,
}
map_texts = [''.join(e.itertext()) for e in ET.parse(figures[0].parent/'map_ch7.svg').iter()
             if e.tag.endswith('text')]
result['checks']['map_ch7_text'] = map_texts

with tempfile.TemporaryDirectory(prefix='vol3_norm_review_') as temp:
    work = Path(temp)
    for f in (COURSE/'practice').glob('*.py'):
        shutil.copy2(f, work/f.name)
    names = [f.stem for f in sorted(work.glob('closed_chain*.py')) if 'pinocchio' not in f.name]
    logs = []
    baseline = []
    for name in names:
        cmd = [sys.executable, '-B', str(work/(name+'.py'))]
        r = subprocess.run(cmd, cwd=work, capture_output=True, text=True, timeout=120)
        baseline.append({'script': name+'.py', 'returncode': r.returncode})
        logs.append(f'$ python -B {name}.py\nexit={r.returncode}\n{r.stdout}{r.stderr}')
    (OUT/'基础示例运行.txt').write_text('\n\n'.join(logs))
    result['checks']['baseline'] = baseline
    sys.path.insert(0, str(work))
    import closed_chain_object_centric as oc
    import closed_chain_manifold as mf
    import closed_chain_planning as plan
    import closed_chain_optimization as opt
    import closed_chain_timing as timing

    # 检验缺失的契约，而非将已知缺陷包装为测试通过。
    poses = [np.array([-.06]), np.array([.06])]
    state_valid = lambda q: abs(q[0]) > .02
    path, info = oc.lift_object_path(poses, lambda p, seed: p.copy(), state_valid, poses[0])
    result['checks']['R01_edge_contract'] = {
        'api_signature': str(inspect.signature(oc.lift_object_path)),
        'returned': info, 'path': path.tolist(),
        'endpoints_valid': all(state_valid(q) for q in path),
        'linear_midpoint_valid': bool(state_valid(path.mean(axis=0))),
        'contract_satisfied': False,
    }

    rng = np.random.default_rng(20261126)
    chart_errors = []
    for u in rng.uniform(-.7, .7, 100):
        q, _ = mf.chart_inverse(np.array([1., 0.]), np.array([[0.], [1.]]),
                                np.array([u]), mf.circle_phi, mf.circle_jac)
        exact = np.array([np.sqrt(1-u*u), u])
        chart_errors.append(np.max(abs(q-exact)))
    result['checks']['chart_inverse'] = {'cases': 100, 'max_exact_solution_error': max(chart_errors),
                                        'acceptance': 'max error < 1e-8'}
    residuals = [mf.circle_phi(np.array([1., h]))[0] for h in [.2, .1, .05]]
    result['checks']['tangent_predictor'] = {'step_sizes': [.2, .1, .05],
                                            'circle_residuals': residuals,
                                            'acceptance': 'step halving gives residual / 4'}
    D1, D2 = opt.difference_matrices(5, 2)
    Q = rng.normal(size=10)
    H = (D1.T@D1 + D2.T@D2).toarray()
    eps = 1e-6
    cost = lambda z: .5*z@H@z
    grad_fd = np.array([(cost(Q+v)-cost(Q-v))/(2*eps) for v in np.eye(10)*eps])
    result['checks']['smoothness_gradient'] = {'max_abs_error': float(max(abs(H@Q-grad_fd))),
                                                'acceptance': 'max error < 1e-7'}
    t, v, u = plan.scalar_topp(np.array([0., .5, 1.]), np.array([2., 2., 2.]), 1.)
    result['checks']['scalar_topp_hand_example'] = {'t': t.tolist(), 'v': v.tolist(),
                                                  'u': u.tolist(), 'acceptance': 'T=2, v=[0,1,0]'}
    try:
        plan.scalar_topp([0., 1.], [0., 0.], 1.)
        fail_result = 'unexpected success'
    except ValueError as e:
        fail_result = str(e)
    result['checks']['scalar_topp_failure'] = fail_result

    # 独立密集检查公式，不调用教学 validate() 作为最终判据。
    s = np.linspace(0, 1, 81)
    vmax, amax = np.array([1., 1.2]), np.array([2., 3.])
    x, u, _ = timing.retime(s, vmax, amax)
    uv, ua = timing.validate(s, x, u, vmax, amax)
    gamma = max(1., uv, np.sqrt(ua))*1.00001
    x, u = x/gamma**2, u/gamma**2
    max_v = max_a = 0.
    for i, ds in enumerate(np.diff(s)):
        z = np.linspace(0, ds, 1001)
        progress = s[i]+z
        speed_sq = np.maximum(0, x[i]+2*z*u[i])
        qp = np.stack([np.ones_like(z), .7*np.pi*np.cos(np.pi*progress)], axis=1)
        qpp = np.stack([np.zeros_like(z), -.7*np.pi**2*np.sin(np.pi*progress)], axis=1)
        max_v = max(max_v, np.max(abs(qp)*np.sqrt(speed_sq[:, None])/vmax))
        max_a = max(max_a, np.max(abs(qpp*speed_sq[:, None]+qp*u[i])/amax))
    result['checks']['LP_independent_dense_validation'] = {
        'segments': 80, 'samples_per_segment': 1001,
        'max_velocity_utilization': max_v, 'max_acceleration_utilization': max_a,
        'endpoint_speed_squared': [float(x[0]), float(x[-1])],
        'acceptance': 'utilization <= 1+1e-9 after documented scaling; endpoint speed 0',
        'limit': 'finite sampling; fixed synthetic path, not closed-chain avoidance trajectory',
        'retime_signature': str(inspect.signature(timing.retime)),
    }

(OUT/'复核结果.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
print(json.dumps({'environment': result['environment'], 'checks': result['checks']},
                 ensure_ascii=False, indent=2))
