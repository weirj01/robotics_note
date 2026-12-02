"""Read-only source snapshots and local references for organization review."""
from pathlib import Path
import hashlib
import importlib.util
import json
import platform
import re
from urllib.parse import unquote

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
spec = importlib.util.spec_from_file_location('delivery', HERE / '2026-11-29_check_course_delivery.py')
delivery = importlib.util.module_from_spec(spec)
spec.loader.exec_module(delivery)
review = ROOT / '审阅记录/2026-11-29_前三册内容组织重新审阅.md'
docs = sorted(ROOT.glob('0[0-3]_*.md'))
snapshots = {}
chapters = []
for doc in docs:
    raw = doc.read_bytes()
    text = raw.decode('utf-8-sig').replace('\r\n', '\n')
    headings = re.findall(r'^## (第\d+章 .+)$', text, re.M)
    if doc.name.startswith(('01_', '02_', '03_')):
        chapters.extend(headings)
    snapshots[doc.name] = {'sha256_bytes': hashlib.sha256(raw).hexdigest(),
                           'sha256_utf8_lf': hashlib.sha256(text.encode()).hexdigest(),
                           'lines': len(text.splitlines()), 'chapter_count': len(headings)}
assert len(chapters) == 19
links = 0
for doc in [review, review.parent / 'README.md', review.parent / '2026-11-29_两轮审阅问题分批修订与复验.md']:
    text = doc.read_text(encoding='utf-8-sig')
    assert len(re.findall(r'^# ', text, re.M)) == 1
    for href in re.findall(r'!?\[[^\]]*\]\(([^)\s]+)\)', delivery.without_code(text)):
        href = unquote(href)
        if re.match(r'\w+://|mailto:', href):
            continue
        name, _, fragment = href.partition('#')
        path = (doc.parent / name).resolve() if name else doc
        if path.name == '2026-11-29_前三册组织重审文件核对.json':
            assert path.parent.exists()
        else:
            assert path.exists(), (doc.name, href)
        if fragment and path.suffix == '.md':
            assert fragment in delivery.anchors(path.read_text(encoding='utf-8-sig')), href
        links += 1
report = {'status': 'passed', 'python': platform.python_version(), 'sources': snapshots,
          'chapters_in_review_scope': len(chapters), 'review_local_links_checked': links,
          'scope': 'source snapshots and record references only; no teaching-code or numerical validation',
          'findings': {'known_context': ['K01', 'K02'], 'normative_open': ['A01', 'A02', 'A03'],
                       'optional_organization_improvements': ['B01', 'B02', 'B03', 'B04', 'B05']}}
(HERE / '2026-11-29_前三册组织重审文件核对.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
print(json.dumps({'status': report['status'], 'chapters': len(chapters), 'local_links': links, 'python': report['python']}))
