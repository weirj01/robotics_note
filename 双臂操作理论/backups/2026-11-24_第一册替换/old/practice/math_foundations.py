"""第一册教学算法，非真机控制器。依赖 numpy；QP 另需 scipy, osqp。"""
import numpy as np

def skew(r):
    x,y,z = r
    return np.array([[0,-z,y],[z,0,-x],[-y,x,0]])

def velocity_transfer(r):
    return np.block([[np.eye(3),-skew(r)],[np.zeros((3,3)),np.eye(3)]])

def transform_wrench(F,R,p):
    f=R@F[:3]
    return np.r_[f,R@F[3:]+np.cross(p,f)]

def dual_jacobians(JL,JR,rL,rR):
    BL=np.linalg.solve(velocity_transfer(rL),JL)
    BR=np.linalg.solve(velocity_transfer(rR),JR)
    return .5*np.hstack([BL,BR]),np.hstack([BL,-BR])

def grasp_matrix(rL,rR):
    return np.hstack([velocity_transfer(rL).T,velocity_transfer(rR).T])

def decompose_wrench(Fg,G):
    Fo=G@Fg
    Fm=np.linalg.pinv(G)@Fo
    return Fo,Fm,Fg-Fm

def dls(J,V,lam):
    return J.T@np.linalg.solve(J@J.T+lam**2*np.eye(J.shape[0]),V)

def nullspace(J):
    return np.eye(J.shape[1])-np.linalg.pinv(J)@J

class Admittance:
    def __init__(self,M,D,K,dt):
        self.M,self.D,self.K=map(lambda v:np.asarray(v,dtype=float),(M,D,K))
        self.dt=dt
        self.x=np.zeros_like(self.M);self.v=np.zeros_like(self.M)
    def step(self,F):
        a=(np.asarray(F)-self.D*self.v-self.K*self.x)/self.M
        self.v+=a*self.dt;self.x+=self.v*self.dt
        return self.x.copy(),self.v.copy()

def solve_qp(Jo,Jc,V,lb,ub,Acol=None,bcol=None,W=None,alpha=1e-4,bc=None):
    import osqp
    import scipy.sparse as sp
    n=Jo.shape[1];W=np.eye(Jo.shape[0]) if W is None else W
    bc=np.zeros(Jc.shape[0]) if bc is None else bc
    P=Jo.T@W@Jo+alpha*np.eye(n);g=-Jo.T@W@V
    A=np.vstack([Jc,np.eye(n)]);l=np.r_[bc,lb];u=np.r_[bc,ub]
    if Acol is not None:
        A=np.vstack([A,Acol]);l=np.r_[l,np.full(len(bcol),-np.inf)];u=np.r_[u,bcol]
    s=osqp.OSQP();s.setup(P=sp.csc_matrix(np.triu(P)),q=g,A=sp.csc_matrix(A),l=l,u=u,verbose=False,eps_abs=1e-7,eps_rel=1e-7)
    r=s.solve()
    if r.info.status_val!=1:raise RuntimeError(r.info.status)
    y=A@r.x
    if np.any(y<l-1e-5) or np.any(y>u+1e-5):raise RuntimeError('constraint residual')
    return r.x

if __name__=='__main__':
    rL=np.array([-.3,0,0]);rR=-rL
    G=grasp_matrix(rL,rR)
    Fg=np.array([40,0,50,0,0,0,-40,0,50,0,0,0])
    Fo,Fm,Fi=decompose_wrench(Fg,G)
    assert np.allclose(G@Fi,0);print('object wrench:',Fo)
    A=Admittance([2],[200],[5000],.001)
    for _ in range(1000): x,v=A.step([10])
    assert np.allclose(x,.002);print('admittance displacement (m):',x)
    Jc=np.array([[1.,-1.]])
    assert np.allclose(nullspace(Jc)@np.array([120,40]),[80,80])
    try:
        dq=solve_qp(np.array([[.5,.05]]),np.array([[1.,-.1]]),np.array([1.]),np.array([-2.,-2.]),np.array([2.,2.]))
        print('QP:',dq);assert np.allclose(dq,[.2,2],atol=1e-5)
    except ImportError:print('QP test skipped: install scipy and osqp')
