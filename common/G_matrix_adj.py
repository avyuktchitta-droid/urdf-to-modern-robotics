import modern_robotics as mr
import numpy as np
from rpy_to_R import rpy_to_R

def create_G_matrix(mass, ixx, iyy, izz, ixy=0, ixz=0, iyz=0, com_xyz=[0,0,0], com_rpy=[0,0,0]):
    """Constructs the 6x6 spatial inertia matrix G for a link."""
    # 1. Create the 3x3 rotational inertia tensor at the CoM
    I_c = np.array([[ixx, ixy, ixz],
                    [ixy, iyy, iyz],
                    [ixz, iyz, izz]])
    
    # 2. Build the 6x6 spatial inertia matrix at the CoM
    G_c = np.block([
        [I_c, np.zeros((3, 3))],
        [np.zeros((3, 3)), mass * np.eye(3)]
    ])
    
    # 3. If CoM is offset, shift it to the link frame using the Adjoint
    if not (np.allclose(com_xyz, 0) and np.allclose(com_rpy, 0)):
        R_com = rpy_to_R(*com_rpy)
        T_link_com = mr.RpToTrans(R_com, np.array(com_xyz))
        
        # --- THE FIX: Invert the transformation matrix! ---
        T_com_link = mr.TransInv(T_link_com) 
        
        AdT = mr.Adjoint(T_com_link)
        # Shift formula: G_link = AdT^T * G_c * AdT
        G_link = AdT.T @ G_c @ AdT
        return G_link
        
    return G_c