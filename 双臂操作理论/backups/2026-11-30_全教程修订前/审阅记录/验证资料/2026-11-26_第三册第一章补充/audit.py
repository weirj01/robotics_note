import sys,json,numpy as np,scipy
from closed_chain_object_centric import lift_object_path,num_segments,interpolate_pose
from closed_chain_planning import lift,valid,chain,pose
print('ENV',sys.version.split()[0],np.__version__,scipy.__version__)
a=np.array([.06283879,.44643266,.89104289]); b=a+np.array([.02,-.02,.1])
p,info=lift_object_path(np.linspace(a,b,31),lambda x,seed:lift(x),valid,lift(a))
print('BASELINE',info,'nodes',len(p),'closure',max(abs(chain(q)[0]) for q in p))
p,info=lift_object_path([a,b],lambda x,seed:lift(a),valid,lift(a))
print('WRONG_TARGET_IK',info,'translation_error_m',float(np.linalg.norm(pose(p[-1])[:2]-b[:2])),'angle_error_rad',float(abs(pose(p[-1])[2]-b[2])))
ik=lambda s,seed: np.array([np.sqrt(1-s*s),s]);check=lambda q:abs(q@q-1)<1e-10
p,info=lift_object_path([0.,.1],ik,check,ik(0.,None))
print('INVALID_EDGE',info,'node_valid',all(check(q) for q in p),'midpoint_residual',float(np.sum(((p[0]+p[1])/2)**2)-1))
p,info=lift_object_path([0.],lambda x,seed:None,lambda q:True,np.zeros(2));print('IK_FAILURE',info)
actual=num_segments(0,np.pi/2,.1,.03);expected=max(actual,int(np.ceil((np.pi/2)/np.deg2rad(2))));print('ANGLE_LIMIT','actual',actual,'with_2degree_bound',expected)
print('CHORD_LENGTH_MM',float(np.linalg.norm([300.,300.])))
r=np.hypot(300.,200.);bound=100+r*np.pi/6;print('DENSITY_EXAMPLE','bound_mm',bound,'segments',max(1,int(np.ceil(bound/10)),15),'nodes',max(1,int(np.ceil(bound/10)),15)+1)
# Check the SO(3) interpolant independently at its endpoints and midpoint.
from scipy.spatial.transform import Rotation
A=np.eye(4);B=np.eye(4);B[:3,:3]=Rotation.from_euler('z',90,degrees=True).as_matrix();B[:3,3]=[.1,.2,.3]
M=interpolate_pose(A,B,.5);print('INTERPOLATION','midpoint_translation',M[:3,3].tolist(),'midpoint_rotation_deg',Rotation.from_matrix(M[:3,:3]).magnitude()*180/np.pi)
