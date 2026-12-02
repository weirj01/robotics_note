"""Delivery checks for the teaching-chain revision; no hardware acceptance."""
from pathlib import Path
import ast
import contextlib
import hashlib
import importlib
import io
import json
import re
import sys
import unicodedata
from urllib.parse import unquote
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
OUT = HERE / '2026-11-29_教学链复验'


def without_code(text):
    return re.sub(r'^```[^\n]*\n.*?^```', '', text, flags=re.M | re.S)


def anchors(text):
    text = without_code(text)
    result = set(re.findall(r'<a\s+(?:id|name)=["\']([^"\']+)', text))
    counts = {}
    for heading in re.findall(r'^#{1,6}\s+(.+)$', text, re.M):
        heading = re.sub(r'<[^>]*>', '', heading).lower()
        slug = ''.join(c for c in heading if unicodedata.category(c)[0] in 'LNM' or c in '-_ ')
        slug = slug.replace(' ', '-')
        count = counts.get(slug, 0)
        counts[slug] = count + 1
        result.add(slug + (f'-{count}' if count else ''))
    return result


def main():
    OUT.mkdir(exist_ok=True)
    destination = OUT / 'delivery_checks.json'
    # This output is itself a linked artifact, so validate its parent until written.
    docs = list(ROOT.glob('0[0-3]_*.md')) + [ROOT / 'README.md', ROOT / 'practice/README.md']
    docs += list((ROOT / 'practice').glob('*.md'))
    docs += list((ROOT / 'assets').glob('0[1-3]_*.md'))
    docs += list((ROOT / '审阅记录').glob('2026-11-29_*01至03*.md'))
    docs += [ROOT / '审阅记录/README.md', ROOT / '审阅记录/2026-11-29_两轮审阅问题分批修订与复验.md']
    errors, links = [], 0
    for doc in dict.fromkeys(docs):
        text = doc.read_text(encoding='utf-8-sig')
        for href in re.findall(r'!?\[[^\]]*\]\(([^)\s]+)\)', without_code(text)):
            href = unquote(href.strip('<>'))
            if re.match(r'\w+://|mailto:', href):
                continue
            name, _, fragment = href.partition('#')
            target = (doc.parent / name).resolve() if name else doc
            links += 1
            if not target.exists() and target != destination:
                errors.append(f'{doc.relative_to(ROOT)}: missing {href}')
            elif fragment and target.suffix == '.md' and fragment not in anchors(target.read_text(encoding='utf-8-sig')):
                errors.append(f'{doc.relative_to(ROOT)}: missing anchor {href}')
    assert not errors, '\n'.join(errors)
    svgs = list((ROOT / 'assets/figures').rglob('*.svg'))
    for svg in svgs:
        ET.parse(svg)
    screenshots = list(OUT.glob('*.png'))
    assert len(screenshots) == 5
    baseline = json.loads((HERE / '2026-11-29_course_progression_baseline.json').read_text(encoding='utf-8-sig'))
    changed, retained = [], []
    allowed = {'cooperative_kinematics_spatial.py', 'closed_chain_spatial_model.py'}
    for relative, digest in baseline.items():
        path = ROOT / relative
        equal = hashlib.sha256(path.read_bytes()).hexdigest() == digest
        (retained if equal else changed).append(relative)
        if path.suffix == '.py' and path.name not in allowed:
            assert equal, relative
    old = json.loads((HERE / '2026-11-29_revision_baseline.json').read_text(encoding='utf-8-sig'))
    preserved_blocks = 0
    for item in old['documents']:
        path = next(ROOT.glob(item['path'][:3] + '*.md'))
        text = path.read_text(encoding='utf-8-sig')
        text = text.replace('python closed_chain_spatial_pipeline.py\npython course_progression_checks.py\n', '')
        for block in item['code_blocks']:
            assert block in text, f'changed old code block in {path.name}'
            preserved_blocks += 1
    parsed = []
    for name in ['math_foundations_models.py', 'course_progression_checks.py', 'coursework_reference.py',
                 'coursework_template.py', 'closed_chain_spatial_pipeline.py', *sorted(allowed)]:
        ast.parse((ROOT / 'practice' / name).read_text(encoding='utf-8-sig'))
        parsed.append(name)
    sys.path.insert(0, str(ROOT / 'practice'))
    regressions = {}
    for module, function in [('cooperative_kinematics', 'test'), ('cooperative_kinematics_spatial', 'main'),
                             ('closed_chain_spatial_model', 'main'), ('closed_chain_spatial_path', 'main')]:
        captured = io.StringIO()
        with contextlib.redirect_stdout(captured):
            getattr(importlib.import_module(module), function)()
        regressions[module + '.' + function] = {'status': 'passed', 'stdout': captured.getvalue()}
    grade = json.loads((ROOT / 'practice/results/coursework_reference_grade.json').read_text())
    assert grade['status'] == 'passed' and sum(grade['cases'].values()) == 84
    report = {'status': 'passed', 'local_links_checked': links, 'svg_xml_checked': len(svgs),
              'screenshots_present': [p.name for p in screenshots], 'preserved_inline_code_blocks': preserved_blocks,
              'baseline_changed_files': changed, 'baseline_retained_files': retained,
              'python_ast_checked': parsed, 'affected_regressions': regressions,
              'reference_grade_cases': grade['cases'], 'human_learning_verified': False,
              'hardware_verified': False}
    destination.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(json.dumps({k: v for k, v in report.items() if k not in ['affected_regressions', 'baseline_retained_files']}, ensure_ascii=False))


if __name__ == '__main__':
    main()
