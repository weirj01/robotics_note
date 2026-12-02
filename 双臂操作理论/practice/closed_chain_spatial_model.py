"""Synthetic spatial 6R + 6R teaching model; no collision or dynamics."""
import numpy as np
from scipy.spatial.transform import Rotation
from math_foundations_models import serial_fk
from closed_chain_spatial_core import ClosedChain, inv_se3, relative_jacobian, numerical_relative_jacobian, numerical_jacobian, project_to_manifold, A
AXES=np.array([[0,0,1],[0,1,0],[0,1,0],[1,0,0],[0,1,0],[1,0,0]],float)
LINKS=np.array([[0,0,.15],[.30,0,0],[.25,0,0],[0,0,.10],[.08,0,0],[.06,0,0]])
def fk(q,base):
    # Same rotate-then-translate model, now taught and maintained in book I.
    return serial_fk(q,base,AXES,LINKS)
def pair(q):return fk(q[:6],[-.3,0,0]),fk(q[6:],[.3,0,0])
def main():
    q0=np.tile([.2,-.45,.8,.3,-.6,.25],2);(L,JL),(R,JR)=pair(q0)
    # The two grasps are fixed relative to an arbitrary reference at their midpoint.
    O=np.eye(4);O[:3,3]=(L[:3,3]+R[:3,3])/2
    cc=ClosedChain(inv_se3(O)@L,inv_se3(O)@R)
    def residual(q):
        (l,_),(r,_)=pair(q);return cc.residual(l,r)
    def rel(q):
        (l,_),(r,_)=pair(q);return inv_se3(l)@r
    J=relative_jacobian(L,R,JL,JR);Jn=numerical_relative_jacobian(rel,q0)
    err=np.max(abs(J-Jn));assert err<1e-6
    q,ok,info=project_to_manifold(q0+np.linspace(-.025,.025,12),residual,tolerance=1e-9)
    assert ok and np.linalg.norm(residual(q))<1e-9
    B1=A(O[:3,3]-L[:3,3])@JL;B2=A(O[:3,3]-R[:3,3])@JR
    C=np.hstack([B1,-B2]);_,sing,Vh=np.linalg.svd(C,full_matrices=True);rank=np.linalg.matrix_rank(C);Z=Vh[rank:].T
    E=.5*np.hstack([B1,B2])@Z
    assert rank==6 and np.linalg.norm(C@Z)<1e-10
    assert np.linalg.matrix_rank(E)==6
    print('relative J max error',err,'projection residual',np.linalg.norm(residual(q)),'iterations',info['iterations'])
    print('normalized cooperative singular values',np.linalg.svd(np.diag([2,2,2,1,1,1])@E,compute_uv=False))
if __name__=='__main__':main()
