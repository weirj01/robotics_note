"""Additional mathematics validation for batch 2. Requires NumPy and SciPy."""
import numpy as np
from scipy.linalg import block_diag
from scipy.spatial.transform import Rotation
from scipy.optimize import minimize, LinearConstraint, Bounds
from cooperative_kinematics import skew, A, inv_se3, ClosedChain, relative_jacobian, closed_jacobian, numerical_jacobian, project_to_manifold, arm2, planar_residual, planar_jacobian, log_se3
from cooperative_kinematics_spatial import pair

def right_jacobian_se3(xi):
    rho, theta = np.asarray(xi)[:3], np.asarray(xi)[3:]
    ad = np.block([[skew(theta), skew(rho)], [np.zeros((3,3)), skew(theta)]])
    J = np.eye(6); term = np.eye(6)
    for k in range(1,31):
        term = term @ (-ad)/(k+1)
        J += term
        if np.linalg.norm(term, np.inf)<1e-15: break
    return J

def residual_jacobian(chain, TL, TR, JL, JR):
    phi = chain.residual(TL,TR)
    Rrel = (inv_se3(TL)@TR)[:3,:3]
    Jb = block_diag(Rrel.T,Rrel.T) @ relative_jacobian(TL,TR,JL,JR)
    return np.linalg.solve(right_jacobian_se3(phi), Jb)

def constrained_step(H,g,Aeq,beq,lb,ub,Aineq=None,bineq=None):
    """Small convex QP using SLSQP (teaching, not real-time). Check primal residuals."""
    H,g,Aeq,beq,lb,ub = map(lambda v:np.asarray(v,float),(H,g,Aeq,beq,lb,ub))
    if np.any(lb>ub): return None, 'empty bounds'
    cs = [LinearConstraint(Aeq,beq,beq)]
    if Aineq is not None:
        Aineq,bineq=np.asarray(Aineq,float),np.asarray(bineq,float)
        cs.append(LinearConstraint(Aineq,-np.inf,bineq))
    x0=np.minimum(np.maximum(np.zeros_like(g),lb),ub)
    r=minimize(lambda z:.5*z@H@z+g@z,x0,jac=lambda z:H@z+g,
               method='SLSQP',bounds=Bounds(lb,ub),constraints=cs,
               options={'ftol':1e-14,'maxiter':100})
    z=r.x
    valid=(r.success and np.all(np.isfinite(z)) and np.max(abs(Aeq@z-beq),initial=0)<1e-7
           and np.all(z>=lb-1e-7) and np.all(z<=ub+1e-7)
           and (Aineq is None or np.all(Aineq@z<=bineq+1e-7)))
    return (z,'converged') if valid else (None, str(r.message))

def effective_jacobian(Jc,JO,rtol=1e-10):
    _,sigma,Vh=np.linalg.svd(Jc,full_matrices=True)
    rank=np.sum(sigma>rtol*(sigma[0] if len(sigma) else 1))
    Z=Vh[rank:].T
    return JO@Z,Z,int(rank)

def main():
    # Synthetic nonidentity grasp rotation: target has nontrivial relative pose.
    q0=np.array([.2,-.45,.8,.3,-.6,.25,-.15,-.5,.75,-.2,.4,.35]); (L,_),(R,_)=pair(q0)
    O=np.eye(4); O[:3,3]=(L[:3,3]+R[:3,3])/2
    chain=ClosedChain(inv_se3(O)@L,inv_se3(O)@R)
    def phi(q):
        (l,_),(r,_)=pair(q); return chain.residual(l,r)
    q=q0+np.linspace(-.08,.12,12);(L,JL),(R,JR)=pair(q)
    J=residual_jacobian(chain,L,R,JL,JR)
    Jn=numerical_jacobian(phi,q,1e-6)
    err=np.max(np.abs(J-Jn));assert np.linalg.norm(phi(q))>.01 and err<2e-7
    print('nonzero Log residual:',np.linalg.norm(phi(q)),'analytic vs FD max abs:',err)
    def jac(q):
        (l,jl),(r,jr)=pair(q);return residual_jacobian(chain,l,r,jl,jr)
    qv,ok,info=project_to_manifold(q,phi,jac,tolerance=1e-9)
    assert ok;print('analytic SE3 projection:',np.linalg.norm(phi(qv)),'iterations:',info['iterations'])
    # Source's 20 mm/s extra motion, isolate geometry with ideal six-dimensional interface.
    L=np.eye(4);R=np.eye(4);L[0,3]=-.3;R[0,3]=.3
    V=np.array([0.,0.,0.,0.,0.,.5]);dq=np.r_[A(L[:3,3])@V,A(R[:3,3])@V]
    J=relative_jacobian(L,R,np.eye(6),np.eye(6));assert np.linalg.norm(J@dq)<1e-12
    dq[6]+=.02;assert np.allclose(J@dq,[.02,0,0,0,0,0]);print('relative velocity injection:',J@dq)
    rng=np.random.default_rng(7)
    for _ in range(40):
        L=np.eye(4);R=np.eye(4)
        L[:3,:3]=Rotation.random(random_state=rng).as_matrix();R[:3,:3]=Rotation.random(random_state=rng).as_matrix()
        L[:3,3],R[:3,3],O=rng.uniform(-.8,.8,(3,3))
        JL,JR=rng.normal(size=(6,7)),rng.normal(size=(6,6))
        C=closed_jacobian(L,R,O,JL,JR);J=relative_jacobian(L,R,JL,JR)
        D=block_diag(L[:3,:3].T,L[:3,:3].T)
        assert np.allclose(J,-D@A(R[:3,3]-O)@C,atol=1e-12)
    print('40 random nonidentity rotations and mixed arm sizes: Jacobian equivalence passed')
    # Linear distance correction in mm units, with left bound, then infeasible bounds.
    J=np.array([[-1.,1.]])
    z,status=constrained_step(np.eye(2),np.zeros(2),J,[-10],[-10,-10],[2,10])
    assert z is not None and np.allclose(z,[2,-8],atol=1e-6);print('bounded QP correction:',z)
    z,status=constrained_step(np.eye(2),np.zeros(2),J,[-10],[-3,-3],[3,3]);assert z is None;print('infeasible QP rejected:',status)
    # Add an inequality (e.g. left arm step must not exceed 1 mm).
    z,status=constrained_step(np.eye(2),np.zeros(2),J,[-10],[-10,-10],[10,10],[[1,0]],[1])
    assert z is not None and np.allclose(z,[1,-9],atol=1e-6)
    # Simplified cooperative Jacobian, compare theory.
    for s in [.1,0.]:
        BL=np.diag([1.,s]);BR=np.eye(2);C=np.hstack([BL,-BR]);JO=.5*np.hstack([BL,BR])
        E,Z,r=effective_jacobian(C,JO);assert r==2 and np.linalg.norm(C@Z)<1e-12
        sv=np.linalg.svd(E,compute_uv=False);expected=[1/np.sqrt(2),s/np.sqrt(1+s*s)]
        assert np.allclose(sv,expected);print('cooperative sigma:',sv,'constraint rank:',r)
    # Closed-loop linearized object task + constraint example (no inequality).
    Jc=np.array([[-1.,1.,0.]]);Jo=np.array([[.5,.5,0.],[0.,0.,1.]])
    phi0=np.array([.01]);eO=np.array([-.03,.02]);H=Jo.T@Jo+1e-8*np.eye(3);g=Jo.T@eO
    z,status=constrained_step(H,g,Jc,-phi0,[-1]*3,[1]*3)
    assert z is not None and np.linalg.norm(Jc@z+phi0)<1e-8 and np.linalg.norm(Jo@z+eO)<1e-6
    print('object + closure linearized QP:',z)
    print('advanced tests passed')
if __name__=='__main__':main()
