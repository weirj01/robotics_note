"""Local 3-D path lifting for the synthetic 6R pair. Not collision certified."""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from closed_chain_spatial_model import fk,pair
from closed_chain_spatial_core import ClosedChain,inv_se3,log_se3

def main():
    q=np.tile([.2,-.45,.8,.3,-.6,.25],2);(L,_),(R,_)=pair(q)
    O=np.eye(4);O[:3,3]=(L[:3,3]+R[:3,3])/2
    CL,CR=inv_se3(O)@L,inv_se3(O)@R;cc=ClosedChain(CL,CR)
    errs=[];cl=[]
    for s in np.linspace(0,1,31):
        T=O.copy();T[:3,3]+=s*np.array([.005,.004,.006]);T[:3,:3]=Rotation.from_rotvec(s*np.array([.01,.01,.015])).as_matrix()
        out=[]
        for base,C,seed in [( [-.3,0,0],CL,q[:6]),([.3,0,0],CR,q[6:])]:
            goal=T@C;f=lambda v:log_se3(inv_se3(goal)@fk(v,base)[0]);sol=least_squares(f,seed,bounds=(-np.pi,np.pi),xtol=1e-12,gtol=1e-12,ftol=1e-12);assert np.linalg.norm(sol.fun)<1e-8
            errs.append(np.linalg.norm(sol.fun));out.append(sol.x)
        qn=np.concatenate(out);assert np.linalg.norm(qn-q)<.2;q=qn;(l,_),(r,_)=pair(q);cl.append(np.linalg.norm(cc.residual(l,r)))
    print('spatial lift 31 nodes; max target residual',max(errs),'max closure residual',max(cl));assert max(cl)<1e-8
if __name__=='__main__':main()
