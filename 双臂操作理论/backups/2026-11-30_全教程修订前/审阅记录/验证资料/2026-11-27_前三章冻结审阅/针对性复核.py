"""Independent calculations for review findings; no teaching files are written."""
from pathlib import Path
import hashlib
import importlib.util
import json
import math
import re
import sys
import xml.etree.ElementTree as ET
import numpy as np

HERE = Path(__file__).resolve().parent
COURSE = HERE.parents[2]
snapshot = json.loads((HERE / '冻结快照.json').read_text())
changed = [name for name, old in snapshot.items()
           if hashlib.sha256((COURSE / name).read_bytes()).hexdigest() != old]
assert not changed, changed


def rx(a):
    c,s = np.cos(a),np.sin(a)
    return np.array([[1,0,0],[0,c,-s],[0,s,c]])


def ry(a):
    c,s = np.cos(a),np.sin(a)
    return np.array([[c,0,s],[0,1,0],[-s,0,c]])


def rz(a):
    c,s = np.cos(a),np.sin(a)
    return np.array([[c,-s,0],[s,c,0],[0,0,1]])


r,p,y = np.deg2rad([30,20,40])
A = rz(y) @ ry(p) @ rx(r)
B = rx(r) @ ry(p) @ rz(y)
angle = np.rad2deg(np.arccos(np.clip((np.trace(A.T @ B)-1)/2,-1,1)))
# These are two possible conventions, not an assertion that either matches an
# unspecified local API. The pure-yaw example cannot distinguish them.
yaw_only_equal = np.allclose(rz(y) @ ry(0) @ rx(0), rx(0) @ ry(0) @ rz(y))
point = np.array([.015,-.005,0.])
world = np.array([.8,0,.5]) + rz(np.pi/2) @ (point+np.array([0,0,.1]))
assert np.allclose(world,[.805,.015,.6])

# Verify the figure discrepancy against actual SVG path coordinates.
fig = COURSE/'assets/figures/03_closed_chain_planning/original_12.svg'
root = ET.parse(fig).getroot()
paths = [e for e in root if e.tag.endswith('}path')]
assert paths[0].get('d').startswith('M40 227 Q34 91 145 62 Q261 32 331 198')
centers = [(float(e.get('cx')),float(e.get('cy'))) for e in root if e.tag.endswith('}circle')]
assert (246.,99.) in centers
u = np.linspace(0,1,100001)[:,None]
segments = [([40,227],[34,91],[145,62]),([145,62],[261,32],[331,198])]
min_distance = min(float(np.min(np.linalg.norm((1-u)**2*np.array(a)+2*u*(1-u)*np.array(b)+u*u*np.array(c)-[246,99],axis=1)))
                   for a,b,c in segments)
assert min_distance > 10 # SVG viewBox units; marker radius is 5, stroke half-width 1.25.

spec = importlib.util.spec_from_file_location('review_manifold', COURSE/'practice/closed_chain_manifold.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
center = np.array([1.,0.]); Z = np.array([[0.],[1.]])
params = np.array([.08])
fixed, _ = m.chart_inverse(center,Z,params,m.circle_phi,m.circle_jac)
lazy, calls, reconstruction, charts = m.chart_walk(lazy=True,h=.08,n=2,radius=.35,eps=.025)
# First point is an uncorrected prediction later reconstructed by project().
radial = lazy[1]
assert abs(m.circle_phi(radial)[0]) < 1e-9
assert abs((Z.T @ (fixed-center))[0]-.08) < 1e-10
assert abs((Z.T @ (radial-center))[0]-.08) > 1e-5

# Positive controls: reproduce the stated Newton step and a successful/failing
# local extension under legal inputs and an explicit analytic arc callback.
q = np.array([1.2,.4]); e=m.circle_phi(q); jac=m.circle_jac(q)
newton = q - np.linalg.pinv(jac) @ e
assert np.allclose(newton,[.975,.325])
assert abs(m.circle_phi(newton)[0]-.05625)<1e-12
adapter = lambda v:m.project(v,m.circle_phi,m.circle_jac)[0]
valid = lambda v:abs(m.circle_phi(v)[0]) < 1e-9
edge, ok = m.constrained_step(center,np.array([0.,1.]),m.circle_jac,adapter,valid,m.circle_connect)
_, fail = m.constrained_step(center,np.array([-1.,0.]),m.circle_jac,adapter,valid,m.circle_connect)
assert ok=='advanced' and edge is not None and fail=='no_tangent_direction'

book = (COURSE/'03_双臂闭链运动规划.md').read_text()
scope = book[:book.index('<a id="ch4">')]
links=[];errors=[]
for match in re.finditer(r'!?\[[^\]]*\]\(([^)]+)\)',scope):
    from urllib.parse import urlsplit,unquote
    target=urlsplit(match.group(1))
    if target.scheme:continue
    dest=COURSE/unquote(target.path) if target.path else COURSE/'03_双臂闭链运动规划.md'
    links.append(match.group(1))
    if not dest.exists():errors.append(match.group(1))
    elif target.fragment and dest.suffix=='.md' and target.fragment not in re.findall(r'<a id="([^"]+)"',dest.read_text()):
        errors.append(match.group(1))
assert not errors,errors
out=dict(date='2026-11-27',python=sys.version.split()[0],numpy=np.__version__,
         frozen_book_sha256=snapshot['03_双臂闭链运动规划.md'],unchanged_frozen_files=len(snapshot),changed_files=changed,
         independent_euler_test=dict(input_degrees=[30,20,40],orientation_difference_degrees=float(angle),pure_yaw_cannot_distinguish=yaw_only_equal),
         tsr_translation_example=world.tolist(),
         original_12_svg_geometry=dict(qnew=[246,99],nearest_curve_distance_in_viewbox_units=min_distance,marker_radius=5),
         lazy_reconstruction=dict(input_u=.08,fixed_chart_point=fixed.tolist(),actual_reconstructed_point=radial.tolist(),
                                  fixed_u=float((Z.T@(fixed-center))[0]),actual_u=float((Z.T@(radial-center))[0]),
                                  conclusion='both satisfy circle; radial reconstruction changes the chart coordinate'),
         positive_controls=dict(newton_first_step=newton.tolist(),newton_residual=float(m.circle_phi(newton)[0]),
                                local_step=ok,antipodal_failure=fail),
         local_links_checked=len(links),link_errors=errors,
         limits='Targeted examples only; no full algorithm rerun, browser DOM test, full source-PDF audit or reader study.')
(HERE/'针对性复核结果.json').write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(out,ensure_ascii=False,indent=2))
