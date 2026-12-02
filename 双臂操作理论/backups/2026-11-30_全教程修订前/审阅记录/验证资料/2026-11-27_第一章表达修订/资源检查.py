"""Checks for the scoped prose/map update; does not rerun teaching algorithms."""
from pathlib import Path
from urllib.parse import unquote, urlsplit
import ast
import hashlib
import json
import re
import sys
import xml.etree.ElementTree as ET
import gi
import cairo

gi.require_version('Rsvg', '2.0')
from gi.repository import Rsvg

HERE = Path(__file__).resolve().parent
COURSE = HERE.parents[2]
FIGURES = COURSE / 'assets/figures/03_closed_chain_planning'
DOCS = [COURSE / name for name in [
    '技术教程文档写作规范.md', '03_双臂闭链运动规划.md', '02_双臂协同运动学.md',
    '00_知识地图与公式速查.md', '审阅记录/README.md',
    'assets/03_教学覆盖核对.md', '审阅记录/2026-11-27_第一章中文表达与教学主线修订.md',
]]
errors = []
links = 0
for path in DOCS:
    text = path.read_text()
    prose = re.sub(r'```.*?```', '', text, flags=re.S)
    prose = re.sub(r'`[^`\n]*`', '', prose)
    math_mode = None
    for match in re.finditer(r'(?<!\\)\${1,2}', prose):
        marker = match.group()
        if math_mode is None:
            math_mode = marker
        elif math_mode == marker:
            math_mode = None
        else:
            errors.append([path.name, 'mixed math delimiters', match.start()])
    if math_mode:
        errors.append([path.name, 'unclosed math delimiter'])
    anchors = re.findall(r'<a id="([^"]+)"', text)
    if len(anchors) != len(set(anchors)):
        errors.append([path.name, 'duplicate anchor'])
    for match in re.finditer(r'!?\[[^\]]*\]\(([^)]+)\)', text):
        target = urlsplit(match.group(1))
        if target.scheme or target.netloc:
            continue
        links += 1
        dest = path.parent / unquote(target.path) if target.path else path
        if not dest.exists():
            errors.append([path.name, match.group(1), 'missing file'])
        elif target.fragment and dest.suffix == '.md':
            if target.fragment not in re.findall(r'<a id="([^"]+)"', dest.read_text()):
                errors.append([path.name, match.group(1), 'missing explicit anchor'])
previous = json.loads((HERE.parent / '2026-11-27_第三册修订/复验结果.json').read_text())
checked_code = []
for name, expected in previous['snapshot_sha256'].items():
    if name.startswith('practice/closed_chain_') and name.endswith('.py'):
        actual = hashlib.sha256((COURSE / name).read_bytes()).hexdigest()
        if actual != expected:
            errors.append([name, 'teaching algorithm changed'])
        checked_code.append(name)
all_svg = list(FIGURES.glob('*.svg'))
for path in all_svg:
    ET.parse(path)
rendered = []
for name in ['map_ch1', 'map_ch1_detail', 'map_book']:
    path = FIGURES / (name + '.svg')
    root = ET.parse(path).getroot()
    w, h = int(root.get('width')), int(root.get('height'))
    surface = cairo.ImageSurface(cairo.FORMAT_ARGB32, w, h)
    context = cairo.Context(surface)
    context.set_source_rgb(1, 1, 1)
    context.paint()
    viewport = Rsvg.Rectangle()
    viewport.x = viewport.y = 0
    viewport.width, viewport.height = w, h
    Rsvg.Handle.new_from_file(str(path)).render_document(context, viewport)
    dest = Path('/tmp') / (name + '_revised.png')
    surface.write_to_png(str(dest))
    rendered.append(str(dest))
generator = COURSE / 'practice/tools/build_planning_maps.py'
ast.parse(generator.read_text())
book = (COURSE / '03_双臂闭链运动规划.md').read_text()
assert '抓取框架' not in book
assert '### 1.3 从关键位姿构造物体路径：插值与取样' in book
assert book.index('## 附录 C') < book.index('以固定基座、静态环境为例')
# Verify essential retained teaching landmarks, not pedagogical adequacy.
for item in ['T_L(q_L)=T_OC_L', '424.3', 'num_segments(',
             '### 1.4 连续 IK', '### 1.5 双臂共同可达性',
             '### 1.6 Leader–Follower', 'TARGET_MISMATCH',
             '完成本章的五个学习任务', 'q:[0,1]\\rightarrow\\mathcal Q_{valid}']:
    assert item in book, item
snapshot_files = DOCS + [generator] + [FIGURES / (n + '.svg') for n in ['map_ch1', 'map_ch1_detail', 'map_book']]
output = dict(date='2026-11-27', python=sys.version.split()[0],
              scope='scoped prose, navigation and SVG checks; algorithms not rerun',
              checked_documents=len(DOCS), checked_local_links=links,
              svg_xml_count=len(all_svg), rendered_maps=rendered,
              unchanged_teaching_scripts=len(checked_code), errors=errors,
              snapshot_sha256={str(p.relative_to(COURSE)): hashlib.sha256(p.read_bytes()).hexdigest()
                               for p in snapshot_files})
(HERE / '资源检查结果.json').write_text(json.dumps(output, ensure_ascii=False, indent=2) + '\n')
assert not errors, errors
print(json.dumps({k: v for k, v in output.items() if k != 'snapshot_sha256'}, ensure_ascii=False))
