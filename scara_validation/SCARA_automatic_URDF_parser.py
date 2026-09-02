import yourdfpy
import modern_robotics as mr
import numpy as np

def create_G_matrix_from_urdf(inertial):
    """Converts a yourdfpy inertial object into a 6x6 Modern Robotics G matrix."""
    if inertial is None or inertial.mass == 0:
        return np.zeros((6, 6))
    
    mass = inertial.mass
    I_c = inertial.inertia
    
    G_c = np.block([
        [I_c, np.zeros((3, 3))],
        [np.zeros((3, 3)), mass * np.eye(3)]
    ])
    
    T_link_com = inertial.origin
    if not np.allclose(T_link_com, np.eye(4)):
        T_com_link = mr.TransInv(T_link_com)
        AdT = mr.Adjoint(T_com_link)
        return AdT.T @ G_c @ AdT
        
    return G_c

# ==========================================
# CONFIGURATION
# ==========================================
urdf_file = 'scara_robot.urdf' 
urdf = yourdfpy.URDF.load(urdf_file)

# Build safe, custom maps to bypass library version issues
link_map = {link.name: link for link in urdf.robot.links}
joint_map = {joint.name: joint for joint in urdf.robot.joints}

# ---------------------------------------------------------
# TOPOLOGICAL SAFETY FIX (Addresses Issue 4 & Issue 5)
# ---------------------------------------------------------
base_link_name = 'base_link' 
ee_link_name = 'tool0' # EXPLICITLY specify the TCP

# Build a safe, public parent map (child_link -> Joint Object)
parent_map = {joint.child: joint for joint in urdf.robot.joints}

def get_kinematic_chain(base, ee):
    """Safely extracts the chronological sequence of joints from Base to EE."""
    chain = []
    curr = ee
    while curr != base:
        if curr not in parent_map:
            raise ValueError(f"Topological Break: No path found from {base} to {ee}")
        joint = parent_map[curr]
        chain.append(joint)
        curr = joint.parent
    chain.reverse()
    return chain

def belongs_to_rigid_island(test_link, root_link):
    """Public API alternative to urdf._path for rigid body lumping."""
    curr = test_link
    while curr != root_link:
        if curr not in parent_map:
            return False # Hit the global root
        joint = parent_map[curr]
        if joint.type != 'fixed':
            return False # Path crossed a moving joint
        curr = joint.parent
    return True

# Extract strictly the moving joints in chronological order
path_joints = get_kinematic_chain(base_link_name, ee_link_name)
moving_joints = [j for j in path_joints if j.type in ['revolute', 'continuous', 'prismatic']]
n_dof = len(moving_joints)

# ---------------------------------------------------------
# DYNAMICS MATRICES
# ---------------------------------------------------------
fk_home = {}

for link_name in urdf.link_map:
    fk_home[link_name] = urdf.get_transform(link_name)

Mlist = []
Slist_temp = []
Glist = []

T_global_prev = fk_home[base_link_name] 

for i, joint in enumerate(moving_joints):
    child_link_name = joint.child
    T_global_curr = fk_home[child_link_name]
    
    # --- MLIST ---
    M_i = mr.TransInv(T_global_prev) @ T_global_curr
    Mlist.append(M_i)
    
    # --- SLIST ---
    R_global, q_global = mr.TransToRp(T_global_curr)
    global_axis = R_global @ joint.axis
    
    if joint.type == 'prismatic':
        s_i = np.concatenate(([0, 0, 0], global_axis)) 
    else:
        s_i = mr.ScrewToAxis(q_global, global_axis, 0)
        
    Slist_temp.append(s_i)
    
    # --- GLIST ---
    child_link = link_map[child_link_name]
    G_link = create_G_matrix_from_urdf(child_link.inertial)
    
    # Safe Rigid Body Island Lumping
    for possible_fixed_link in urdf.robot.links:
        if possible_fixed_link.name != child_link_name:
            if belongs_to_rigid_island(possible_fixed_link.name, child_link_name):
                fixed_inertial = possible_fixed_link.inertial
                
                if fixed_inertial is not None and fixed_inertial.mass > 0:
                    G_fixed = create_G_matrix_from_urdf(fixed_inertial)
                    T_link_to_fixed = mr.TransInv(T_global_curr) @ fk_home[possible_fixed_link.name]
                    AdT = mr.Adjoint(mr.TransInv(T_link_to_fixed))
                    G_link += AdT.T @ G_fixed @ AdT
                    
    Glist.append(G_link)
    T_global_prev = T_global_curr

# --- MLIST END EFFECTOR CAP ---
T_ee_global = fk_home[ee_link_name]
M_ee = mr.TransInv(T_global_prev) @ T_ee_global
Mlist.append(M_ee)

# ==========================================
# CONVERT AND RUN INVERSE DYNAMICS
# ==========================================
# Convert Slist to the matrix format expected by Modern Robotics
Slist = np.column_stack(Slist_temp)

# Create dummy states for static home-position testing
thetalist = np.array([
    np.deg2rad(30),
    np.deg2rad(-20),
    -0.05,
    np.deg2rad(15)
])       
dthetalist = np.zeros(n_dof)      
ddthetalist = np.zeros(n_dof)     

# Environmental parameters
g = np.array([0, 0, -9.81])       
Ftip = np.zeros(6)                

# Calculate!
try:
    tau = mr.InverseDynamics(thetalist, dthetalist, ddthetalist, g, Ftip, Mlist, Glist, Slist)
    
    print("\n" + "="*45)
    print("         INVERSE DYNAMICS OUTPUT")
    print("="*45)
    print(f"Test Configuration: thetalist = {thetalist}")
    print(f"Gravity Vector:     g = {g}")
    print("-" * 45)
    print("Calculated Joint Torques/Forces:")
    
    for i in range(n_dof):
        if np.allclose(Slist[0:3, i], 0):
            unit = "N "
        else:
            unit = "Nm"
        print(f"  Joint {i+1}: {tau[i]:>8.4f} {unit}")
        
    print("="*45 + "\n")
except Exception as e:
    print(f"\n[!] Inverse Dynamics failed to execute: {e}")
    print(f"    Check matrix shapes -> Mlist: {len(Mlist)}, Glist: {len(Glist)}, Slist: {Slist.shape}")