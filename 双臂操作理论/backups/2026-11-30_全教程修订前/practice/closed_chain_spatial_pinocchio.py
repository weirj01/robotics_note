"""Optional Pinocchio URDF adapter. Not executed in this package: needs pinocchio and user URDF.
Joint vectors in this module are configurations (nq); Jacobian columns are tangent velocities (nv).
"""
import numpy as np
from scipy.linalg import block_diag
from closed_chain_spatial_core import inv_se3, A, ClosedChain
from closed_chain_spatial_advanced import right_jacobian_se3

class DualFrameModel:
    def __init__(self, urdf, left_tcp_frame, right_tcp_frame, C_L, C_R):
        import pinocchio as pin
        self.pin=pin; self.model=pin.buildModelFromUrdf(urdf); self.data=self.model.createData()
        self.ids=[self.model.getFrameId(n) for n in (left_tcp_frame,right_tcp_frame)]
        if any(i>=self.model.nframes for i in self.ids): raise ValueError('TCP frame missing in URDF')
        self.chain=ClosedChain(C_L,C_R)

    def evaluate(self,q):
        pin=self.pin; m=self.model; d=self.data
        pin.computeJointJacobians(m,d,q);pin.updateFramePlacements(m,d)
        T_L,T_R=[d.oMf[i].homogeneous.copy() for i in self.ids]
        JL,JR=[pin.getFrameJacobian(m,d,i,pin.ReferenceFrame.LOCAL_WORLD_ALIGNED).copy() for i in self.ids]
        # Shared URDF: both Jacobians already have nv columns. Do not hstack.
        D=block_diag(T_L[:3,:3].T,T_L[:3,:3].T)
        Jr=D@(JR-A(T_R[:3,3]-T_L[:3,3])@JL)
        Rrel=(inv_se3(T_L)@T_R)[:3,:3]
        phi=self.chain.residual(T_L,T_R)
        Jphi=np.linalg.solve(right_jacobian_se3(phi),block_diag(Rrel.T,Rrel.T)@Jr)
        return phi,Jphi

    def verify(self,q,eps=1e-6):
        phi,J=self.evaluate(q);cols=[]
        for i in range(self.model.nv):
            v=np.zeros(self.model.nv);v[i]=eps
            a=self.evaluate(self.pin.integrate(self.model,q,v))[0]
            b=self.evaluate(self.pin.integrate(self.model,q,-v))[0]
            cols.append((a-b)/(2*eps))
        Jnum=np.column_stack(cols)
        return np.max(np.abs(J-Jnum))
