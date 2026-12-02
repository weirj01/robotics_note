"""Current-version verification, independent of historical audit interfaces."""
from pathlib import Path
from urllib.parse import unquote,urlsplit
import ast
import hashlib
import json
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
import numpy as np

HERE=Path(__file__).resolve().parent
COURSE=HERE.parents[2]
PRACTICE=COURSE/'practice'
BOOK=COURSE/'03_双臂闭链运动规划.md'


def verify():
    resources_only='--resources-only' in sys.argv
    previous=json.loads((HERE/'复验结果.json').read_text()) if resources_only else None
    if resources_only:
        for name,expected in previous['snapshot_sha256'].items():
            if name.endswith('.py'):
                assert hashlib.sha256((COURSE/name).read_bytes()).hexdigest()==expected, name
    else:
        (HERE/'复验结果.json').write_text('{"status":"running; verification not yet complete"}\n')
    # Only current teaching entry points; old evidence remains an immutable snapshot.
    entries=['closed_chain_object_centric','closed_chain_manifold','closed_chain_planning',
             'closed_chain_optimization','closed_chain_timing','closed_chain_spatial_core',
             'closed_chain_spatial_model','closed_chain_spatial_advanced','closed_chain_spatial_path',
             'closed_chain_checks','closed_chain_singularity','closed_chain_pipeline']
    runs=[];log=[]
    for name in ([] if resources_only else entries):
        result=subprocess.run([sys.executable,'-B',str(PRACTICE/(name+'.py'))],
                              capture_output=True,text=True,
                              env=dict(os.environ,OPENBLAS_NUM_THREADS='1'),timeout=100)
        runs.append(dict(entry=name,returncode=result.returncode))
        log.append(f'$ OPENBLAS_NUM_THREADS=1 python -B practice/{name}.py\n'
                   +result.stdout+result.stderr)
    if resources_only:
        runs=previous['entries']
    else:
        (HERE/'运行日志.txt').write_text('\n'.join(log))
    assert all(r['returncode']==0 for r in runs),runs
    sys.path.insert(0,str(PRACTICE))
    from closed_chain_planning import chain,distances,MARGIN
    from closed_chain_pipeline import PlanarSegment
    data=np.load(PRACTICE/'results/03_closed_chain_pipeline.npz')
    q,qd,qdd=data['q'],data['qd'],data['qdd']
    metrics=dict(samples=len(q),closure=float(max(abs(chain(v)[0]) for v in q)),
                 distance=float(min(np.min(distances(v)) for v in q)),
                 velocity=float(np.max(np.abs(qd)/data['vmax'])),
                 acceleration=float(np.max(np.abs(qdd)/data['amax'])))
    assert metrics['closure']<1e-6 and metrics['distance']>=MARGIN
    assert metrics['velocity']<=1 and metrics['acceleration']<=1
    # Independent checks on the saved output: joins are stops and actual object
    # curves must not be replaced with endpoint joint-linear interpolation.
    nodes=data['optimized'];offsets=np.arange(len(nodes))*1000
    assert np.max(np.abs(qd[offsets]))<1e-8 and np.max(np.abs(qdd[offsets]))<1e-8
    chord_errors=[abs(chain((a+b)/2)[0]) for a,b in zip(nodes[:-1],nodes[1:])]
    exact_errors=[abs(chain(PlanarSegment(a,b).at(.5))[0]) for a,b in zip(nodes[:-1],nodes[1:])]
    assert max(exact_errors)<1e-9 and max(chord_errors)>1e-5
    metrics.update(max_joint_chord_closure_error=float(max(chord_errors)),
                   max_actual_curve_midpoint_error=float(max(exact_errors)),
                   all_joins_stopped=True)
    # Parse each SVG and render every chapter/book map + corrected source figure.
    import gi
    gi.require_version('Rsvg','2.0')
    from gi.repository import Rsvg
    import cairo
    figures=COURSE/'assets/figures/03_closed_chain_planning'
    all_svg=list(figures.glob('*.svg'))
    for path in all_svg:ET.parse(path)
    maps=[figures/'map_book.svg',*sorted(figures.glob('map_ch*.svg'))]
    surface=cairo.ImageSurface(cairo.FORMAT_ARGB32,1800,2100)
    ctx=cairo.Context(surface);ctx.set_source_rgb(1,1,1);ctx.paint()
    for i,path in enumerate(maps):
        root=ET.parse(path).getroot();w,h=float(root.get('width')),float(root.get('height'))
        viewport=Rsvg.Rectangle();viewport.x=viewport.y=0;viewport.width=w;viewport.height=h
        ctx.save();ctx.translate(10+(i%3)*600,10+(i//3)*700);scale=min(580/w,670/h)
        ctx.scale(scale,scale);Rsvg.Handle.new_from_file(str(path)).render_document(ctx,viewport);ctx.restore()
    surface.write_to_png(str(HERE/'九张地图.png'))
    # Save full-size maps for visual inspection in /tmp, without adding duplicates to course assets.
    for path in maps+[figures/'original_33.svg']:
        handle=Rsvg.Handle.new_from_file(str(path));root=ET.parse(path).getroot()
        if root.get('width','').endswith('%'):
            w,h=map(float,root.get('viewBox').split()[2:])
        else:w,h=float(root.get('width')),float(root.get('height'))
        image=cairo.ImageSurface(cairo.FORMAT_ARGB32,int(w),int(h));c=cairo.Context(image)
        c.set_source_rgb(1,1,1);c.paint();v=Rsvg.Rectangle();v.x=v.y=0;v.width=w;v.height=h
        handle.render_document(c,v);image.write_to_png('/tmp/dual_arm_'+path.stem+'.png')
    # Current files and explicit MD anchors. Historical audit findings retain past tense.
    docs=[BOOK,COURSE/'README.md',COURSE/'00_知识地图与公式速查.md',
          PRACTICE/'README.md',COURSE/'assets/03_教学覆盖核对.md',
          COURSE/'assets/03_来源质量审核.md',COURSE/'审阅记录/README.md',
          COURSE/'审阅记录/2026-11-27_第三册教学修订与复验.md',HERE/'README.md']
    errors=[];link_count=0
    for path in docs:
        text=path.read_text()
        assert text.count('$$')%2==0,path
        prose=re.sub(r'```.*?```','',text,flags=re.S)
        assert sum(line.startswith('# ') for line in prose.splitlines())==1,path
        for match in re.finditer(r'!?\[[^\]]*\]\(([^)]+)\)',text):
            target=match.group(1);parts=urlsplit(target)
            if parts.scheme or parts.netloc:continue
            link_count+=1
            dest=path.parent/unquote(parts.path) if parts.path else path
            if not dest.exists():errors.append([str(path),target]);continue
            if parts.fragment and dest.suffix=='.md':
                # This repository uses explicit anchors for numbered teaching sections.
                explicit=re.findall(r'<a id="([^"]+)"',dest.read_text())
                if parts.fragment not in explicit:errors.append([str(path),target,'missing explicit anchor'])
    files=[BOOK,COURSE/'技术教程文档写作规范.md',*PRACTICE.glob('closed_chain_*.py'),
           *all_svg,PRACTICE/'demos/03_closed_chain_planning.html']
    snapshot={str(path.relative_to(COURSE)):hashlib.sha256(path.read_bytes()).hexdigest() for path in files}
    for path in PRACTICE.glob('closed_chain_*.py'):ast.parse(path.read_text())
    output=dict(date='2026-11-27',entries=runs,runtime_reused_for_unchanged_code=resources_only,pipeline_independent_metrics=metrics,
                svg_xml_count=len(all_svg),rendered_maps=len(maps),
                checked_local_links=link_count,link_errors=errors,snapshot_sha256=snapshot,
                scope='current model checks; no real hardware, full source audit or actual-reader study')
    (HERE/'复验结果.json').write_text(json.dumps(output,ensure_ascii=False,indent=2)+'\n')
    assert not errors,errors
    print(json.dumps({k:v for k,v in output.items() if k!='snapshot_sha256'},ensure_ascii=False))


if __name__=='__main__':verify()
