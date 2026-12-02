"""第二册教学代码。依赖 numpy scipy；运行 python closed_chain_spatial_core.py。"""
import numpy as np
from scipy.linalg import block_diag
from scipy.spatial.transform import Rotation

def skew(v):
    x,y,z=v
    return np.array([[0,-z,y],[z,0,-x],[-y,x,0]])

def inv_se3(T):
    out=np.eye(4);out[:3,:3]=T[:3,:3].T;out[:3,3]=-out[:3,:3]@T[:3,3];return out

def log_se3(T):
    t=Rotation.from_matrix(T[:3,:3]).as_rotvec();a=np.linalg.norm(t);S=skew(t)
    c=1/12+a*a/720 if a<1e-4 else (1-.5*a/np.tan(.5*a))/a**2
    return np.r_[(np.eye(3)-.5*S+c*S@S)@T[:3,3],t]

class ClosedChain:
    def __init__(self,CL,CR):
        self.CL,self.CR=CL,CR;self.target=inv_se3(CL)@CR
    def residual(self,TL,TR): return log_se3(inv_se3(self.target)@inv_se3(TL)@TR)
    def object_poses(self,TL,TR): return TL@inv_se3(self.CL),TR@inv_se3(self.CR)
    def targets(self,TO): return TO@self.CL,TO@self.CR

def A(r): return np.block([[np.eye(3),-skew(r)],[np.zeros((3,3)),np.eye(3)]])
def relative_jacobian(TL,TR,JL,JR):
    return block_diag(TL[:3,:3].T,TL[:3,:3].T)@np.hstack([-A(TR[:3,3]-TL[:3,3])@JL,JR])
def closed_jacobian(TL,TR,pO,JL,JR):
    return np.hstack([A(pO-TL[:3,3])@JL,-A(pO-TR[:3,3])@JR])
def numerical_jacobian(fn,q,eps=1e-6):
    q=np.asarray(q,float);return np.column_stack([(np.asarray(fn(q+d))-np.asarray(fn(q-d)))/(2*eps) for d in np.eye(len(q))*eps])
def numerical_relative_jacobian(fn,q,eps=1e-6):
    cols=[]
    for d in np.eye(len(q))*eps:
        P,M=fn(q+d),fn(q-d)
        cols.append(np.r_[P[:3,3]-M[:3,3],Rotation.from_matrix(P[:3,:3]@M[:3,:3].T).as_rotvec()]/(2*eps))
    return np.column_stack(cols)
def cts_transform(rL,rR,beta=.5):
    AL,AR=A(rL),A(rR);BL,BR=A(-np.asarray(rL)),A(-np.asarray(rR))
    return np.block([[(1-beta)*BL,beta*BR],[-BL,BR]]),np.block([[AL,-beta*AL],[AR,(1-beta)*AR]])
def cts_jacobian(JL,JR,rL,rR,beta=.5):
    S,_=cts_transform(rL,rR,beta);J=S@block_diag(JL,JR);return J[:6],J[6:]
def decompose_velocity(VL, VR, S):
    """V_i: geometric velocity at grasp point, common axes. Return Va,Vd."""
    v = S @ np.r_[VL, VR]
    return v[:6], v[6:]
def compose_velocity(Va, Vd, S_inv):
    v = S_inv @ np.r_[Va,Vd]
    return v[:6],v[6:]
def decompose_wrench(FL, FR, S_inv):
    """Wrench of arm on object at grasp point, common axes. Return Fa,Fd."""
    f = S_inv.T @ np.r_[FL,FR]
    return f[:6],f[6:]
def compose_wrench(Fa,Fd,S):
    f = S.T @ np.r_[Fa,Fd]
    return f[:6],f[6:]
def project_to_manifold(q_init,residual_fn,jacobian_fn=None,q_min=None,q_max=None,residual_scale=None,tolerance=1e-6,damping=1e-3,max_step=.2,max_iters=50,validity_fn=None):
    q=np.asarray(q_init,float).copy();lo=np.full_like(q,-np.inf) if q_min is None else np.asarray(q_min);hi=np.full_like(q,np.inf) if q_max is None else np.asarray(q_max)
    scale=np.ones_like(residual_fn(q)) if residual_scale is None else np.asarray(residual_scale,float)
    if np.any(scale<=0) or damping<=0 or max_step<=0: raise ValueError('positive scales, damping and step required')
    hist=[]
    def result(ok,reason): return q,ok,dict(reason=reason,history=hist,iterations=max(0,len(hist)-1))
    if np.any(q<lo) or np.any(q>hi): return result(False,'invalid_seed')
    for k in range(max_iters+1):
        e=np.asarray(residual_fn(q))/scale;err=np.linalg.norm(e);hist.append(err)
        if not np.isfinite(err):return result(False,'nonfinite_residual')
        if err<=tolerance:
            ok=validity_fn is None or bool(validity_fn(q));return result(ok,'converged' if ok else 'invalid_configuration')
        if k==max_iters:break
        J=(numerical_jacobian(residual_fn,q) if jacobian_fn is None else jacobian_fn(q))/scale[:,None]
        if not np.all(np.isfinite(J)):return result(False,'nonfinite_jacobian')
        dq=-J.T@np.linalg.solve(J@J.T+damping*damping*np.eye(len(e)),e)
        dq*=min(1,max_step/max(np.linalg.norm(dq),1e-15))
        for i in range(15):
            trial=q+2.**(-i)*dq
            if np.any(trial<lo) or np.any(trial>hi):continue
            if np.linalg.norm(residual_fn(trial)/scale)<err:q=trial;break
        else:return result(False,'no_descent_step')
    return result(False,'max_iterations')

def arm2(q,b):
    a,c=q;u=a+c
    p=np.array([b+.5*np.cos(a)+.5*np.cos(u),.5*np.sin(a)+.5*np.sin(u)])
    J=.5*np.array([[-np.sin(a)-np.sin(u),-np.sin(u)],[np.cos(a)+np.cos(u),np.cos(u)]])
    return p,J

def planar_residual(q):
    L,_=arm2(q[:2],-.5);R,_=arm2(q[2:],.5);return np.array([np.linalg.norm(R-L)-.4])
def planar_jacobian(q):
    L,JL=arm2(q[:2],-.5);R,JR=arm2(q[2:],.5);r=R-L;d=np.linalg.norm(r)
    if d<1e-12:return np.full((1,4),np.nan)
    return np.r_[-r@JL/d,r@JR/d][None,:]
def weighted_step(J,e,W):
    B=np.linalg.solve(W,J.T);return -B@np.linalg.solve(J@B,e)
def hierarchical_step(Jc,phi,Jo,e):
    P=np.linalg.pinv(Jc);dc=-P@phi;N=np.eye(Jc.shape[1])-P@Jc
    return dc+N@np.linalg.pinv(Jo@N)@(-e-Jo@dc)

def test():
    CL=np.eye(4);CR=np.eye(4);CL[0,3]=-.3;CR[0,3]=.3
    chain=ClosedChain(CL,CR);TL,TR=chain.targets(np.eye(4));assert np.allclose(chain.residual(TL,TR),0)
    TR2=TR.copy();TR2[0,3]+=.002;assert np.allclose(chain.residual(TL,TR2),[.002,0,0,0,0,0])
    J=np.eye(6);rL=TL[:3,3];rR=TR[:3,3];Jr=relative_jacobian(TL,TR,J,J);Jc=closed_jacobian(TL,TR,np.zeros(3),J,J)
    v=np.array([0,0,0,0,0,.5]);dq=np.r_[A(rL)@v,A(rR)@v];assert np.allclose(Jr@dq,0);assert np.allclose(Jr,-A(rR)@Jc)
    # planar pose FK with independent rotation at each TCP, test relative geometric Jacobian
    def fk(q,b):
        p,Jp=arm2(q,b);T=np.eye(4);T[:3,:3]=Rotation.from_rotvec([0,0,sum(q)]).as_matrix();T[:2,3]=p
        J=np.zeros((6,2));J[:2]=Jp;J[5]=1;return T,J
    q=np.deg2rad([65,-75,115,60]);L,JL=fk(q[:2],-.5);R,JR=fk(q[2:],.5)
    fn=lambda z:inv_se3(fk(z[:2],-.5)[0])@fk(z[2:],.5)[0]
    assert np.allclose(relative_jacobian(L,R,JL,JR),numerical_relative_jacobian(fn,q),atol=1e-8)
    rng=np.random.default_rng(42)
    for beta in [0,.5,1]:
        S,Si=cts_transform(rL,rR,beta);assert np.allclose(S@Si,np.eye(12));v,f=rng.normal(size=(2,12));assert np.allclose(f@v,(Si.T@f)@(S@v))
        assert np.allclose(np.r_[compose_velocity(*decompose_velocity(v[:6],v[6:],S),Si)],v)
        assert np.allclose(np.r_[compose_wrench(*decompose_wrench(f[:6],f[6:],Si),S)],f)
        G=np.hstack([A(rL).T,A(rR).T]);assert np.allclose(G@S.T@np.r_[np.zeros(6),rng.normal(size=6)],0)
        jl,jr=rng.normal(size=(2,6,7));ja,jd=cts_jacobian(jl,jr,rL,rR,beta);fc=Si.T@f;assert np.allclose(block_diag(jl,jr).T@f,ja.T@fc[:6]+jd.T@fc[6:])
    assert np.allclose(planar_jacobian(q),numerical_jacobian(planar_residual,q),atol=1e-8)
    out,ok,info=project_to_manifold(q,planar_residual,planar_jacobian);assert ok;print('平面闭链投影:',out,'残差:',planar_residual(out),'迭代:',info['iterations'])
    out,ok,_=project_to_manifold([1.7,1.2],lambda x:np.array([x@x-1]));assert ok;print('单位圆投影:',out)
    _,ok,_=project_to_manifold([0,0],lambda x:np.array([x@x-1]));assert not ok
    assert np.allclose(weighted_step(np.array([[-1.,1.]]),np.array([10.]),np.diag([9.,1.])),[1,-9])
    print('全部测试通过：SE(3)、相对 Jacobian、CTS 功率、内力、投影与加权修正')
if __name__=='__main__':test()
