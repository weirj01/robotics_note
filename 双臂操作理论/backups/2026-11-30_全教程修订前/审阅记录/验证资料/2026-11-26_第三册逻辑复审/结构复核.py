"""保存本次逻辑复审的版本与图示材料；不自动判断教学语义。"""
from pathlib import Path
from urllib.parse import unquote, urlsplit
import hashlib
import json
import platform
import re
import xml.etree.ElementTree as ET


HERE = Path(__file__).resolve().parent
COURSE = HERE.parents[2]
REPORT = COURSE / '审阅记录/2026-11-26_第三册章节逻辑与地图语义复审.md'
FIGURES = COURSE / 'assets/figures/03_closed_chain_planning'
PRIOR = HERE.parent / '2026-11-26_第三册/复核结果.json'
NS = '{http://www.w3.org/2000/svg}'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def local_links(path):
    checks = []
    for target in re.findall(r'!?\[[^\]]*\]\(([^)]+)\)', path.read_text()):
        parts = urlsplit(target)
        if parts.scheme or parts.netloc:
            continue
        resolved = path.parent / unquote(parts.path) if parts.path else path
        checks.append(dict(target=target, exists=resolved.exists()))
    return checks


def main():
    previous = json.loads(PRIOR.read_text())['snapshot_sha256']
    comparisons = {}
    snapshot = {}
    for name, expected in previous.items():
        actual = sha(COURSE / name)
        snapshot[name] = actual
        comparisons[name] = dict(previous=expected, current=actual,
                                 unchanged=(actual == expected))

    maps = {}
    for path in [FIGURES / 'map_book.svg', *sorted(FIGURES.glob('map_ch*.svg'))]:
        root = ET.parse(path).getroot()
        maps[path.name] = dict(
            sha256=sha(path), width=root.get('width'), height=root.get('height'),
            text=[dict(x=e.get('x'), y=e.get('y'), text=''.join(e.itertext()))
                  for e in root.iter(NS + 'text')],
            paths=[dict(e.attrib) for e in root if e.tag == NS + 'path'],
        )

    # 实际渲染仅用于观察布局及连线；节点文本和连线本身不证明逻辑成立。
    import gi
    gi.require_version('Rsvg', '2.0')
    from gi.repository import Rsvg
    import cairo

    surface = cairo.ImageSurface(cairo.FORMAT_ARGB32, 1200, 1680)
    context = cairo.Context(surface)
    context.set_source_rgb(1, 1, 1)
    context.paint()
    for index, path in enumerate(sorted(FIGURES.glob('map_ch*.svg'))):
        root = ET.parse(path).getroot()
        scale = min(580 / float(root.get('width')), 400 / float(root.get('height')))
        context.save()
        context.translate(10 + index % 2 * 600, 10 + index // 2 * 420)
        context.scale(scale, scale)
        viewport = Rsvg.Rectangle()
        viewport.x, viewport.y = 0, 0
        viewport.width = float(root.get('width'))
        viewport.height = float(root.get('height'))
        Rsvg.Handle.new_from_file(str(path)).render_document(context, viewport)
        context.restore()
    surface.write_to_png(str(HERE / '八章地图渲染核对.png'))

    data = dict(
        environment=dict(python=platform.python_version(),
                         pygobject=gi.__version__, cairo=cairo.version),
        snapshot_sha256=snapshot,
        prior_evidence_comparison=comparisons,
        maps=maps,
        rendered_chapter_maps=8,
        scope=dict(new_numerical_runs=False, new_full_source_audit=False,
                   real_browser_validation=False, hardware_validation=False,
                   semantic_judgment='人工逐章追踪，见审阅正文；本脚本不判断教学质量'),
    )
    output = HERE / '结构复核结果.json'
    output.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    checked_docs = [REPORT, COURSE / 'README.md',
                    COURSE / '审阅记录/README.md', HERE / 'README.md']
    links = {str(p.relative_to(COURSE)): local_links(p) for p in checked_docs}
    data['local_link_checks'] = links
    output.write_text(
        json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    broken = [(p, x['target']) for p, values in links.items()
              for x in values if not x['exists']]
    py_names = [k for k in comparisons if k.endswith('.py')]
    print(json.dumps(dict(
        book_unchanged=comparisons['03_双臂闭链运动规划.md']['unchanged'],
        compared_python_files=len(py_names),
        unchanged_python_files=sum(comparisons[k]['unchanged'] for k in py_names),
        map_files=len(maps), rendered_chapter_maps=8,
        checked_local_links=sum(map(len, links.values())), broken_local_links=broken,
    ), ensure_ascii=False))
    assert not broken, broken


if __name__ == '__main__':
    main()
