import yourdfpy
import modern_robotics as mr
import numpy as np
import warnings
from scipy.optimize import differential_evolution
from pathlib import Path

urdf_file = Path(__file__).parent / "Arm assembly.urdf"

def create_G_matrix_from_urdf(inertial):
    """Converts a yourdfpy inertial object into a 6x6 Modern Robotics G matrix."""
    if inertial is None:
        return np.zeros((6, 6))
    
    mass = inertial.mass
    I_c = inertial.inertia # 3x3 inertia tensor at CoM
    
    # Build 6x6 spatial inertia at CoM
    G_c = np.block([
        [I_c, np.zeros((3, 3))],
        [np.zeros((3, 3)), mass * np.eye(3)]
    ])
    
    # If the CoM is offset from the link frame, shift it using the Adjoint matrix
    T_link_com = inertial.origin # 4x4 transformation matrix of CoM
    if not np.allclose(T_link_com, np.eye(4)):
        
        # --- Inverse transformation to shift from CoM to Link Frame ---
        T_com_link = mr.TransInv(T_link_com)
        
        AdT = mr.Adjoint(T_com_link)
        G_link = AdT.T @ G_c @ AdT # Shift formula
        return G_link
        
    return G_c

# ==========================================
# MULTIPROCESSING FIX: Global Objective Function
# ==========================================
def objective_function(thetalist, target_joint, dthetalist, ddthetalist, g, Ftip, Mlist, Glist, Slist):
    """Global objective function required for multiprocessing pickling."""
    tau = mr.InverseDynamics(thetalist, dthetalist, ddthetalist, g, Ftip, Mlist, Glist, Slist)
    # Minimize negative absolute torque to find the maximum
    return -np.abs(tau[target_joint])

def find_worst_case_torques(Mlist, Glist, Slist, joint_limits, n_dof):
    """
    Finds the maximum absolute torque for each joint and the configuration that causes it.
    Utilizes CPU multiprocessing (workers=-1) to distribute the load across all CPU cores.
    """
    g = np.array([0, 0, -9.81])
    # ------------------------------------------
    # PAYLOAD WRENCH CALCULATION (DUPLO BRICK)
    # ------------------------------------------
    mass_payload = 0.050  # 50 grams
    g_space = np.array([0.0, 0.0, -9.81]) 
    
    # Force required by the robot to hold the brick against gravity
    force_payload_local = -1 * mass_payload * g_space 
    
    # 1. Base mechanical midpoint of the grippers (from URDF)
    base_midpoint = np.array([-0.1039295, 0.0839455, 0.116635])
    
    # 2. Estimated offset to physical fingertips (e.g., assuming fingers extend 4 cm out along Z)
    fingertip_offset = np.array([0.0, 0.0, 0.040])
    
    # 3. Payload CoM offset (Cantilevered Edge Grasp)
    # The brick is 9.56 cm long. If grabbed by the edge, the CoM sits half that length outward.
    payload_com_offset = np.array([0.0, 0.0, 0.0478]) 
    
    # Calculate the precise vector from Link5 origin to the DUPLO's center of mass
    r_grasp = base_midpoint + fingertip_offset + payload_com_offset
    
    # Calculate the resulting moment caused by the cantilevered DUPLO brick
    moment_payload = np.cross(r_grasp, force_payload_local)
    
    # Construct the 6-vector spatial wrench Ftip = [mx, my, mz, fx, fy, fz]
    Ftip = np.concatenate((moment_payload, force_payload_local))
    
    # Assumed kinematic state (Constant velocity and acceleration)
    dthetalist = np.full(n_dof, 0.5)
    ddthetalist = np.full(n_dof, 0.5)

    max_torques = np.zeros(n_dof)
    worst_case_configs = np.zeros((n_dof, n_dof))

    for target_joint in range(n_dof):
        
        print(f"Optimizing for maximum torque on Joint {target_joint + 1}...")
        
        # Package the extra arguments required by our global objective function
        extra_args = (target_joint, dthetalist, ddthetalist, g, Ftip, Mlist, Glist, Slist)
        
        # Suppress SciPy warnings for tight/padded bounds during optimization
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            
            # Run Differential Evolution with CPU Multiprocessing enabled (workers=-1)
            result = differential_evolution(
                objective_function, 
                bounds=joint_limits, 
                args=extra_args, # Pass the packaged local variables here
                strategy='best1bin', 
                popsize=15, 
                tol=0.01, 
                mutation=(0.5, 1), 
                recombination=0.7,
                workers=-1  
            )

        if result.success:
            max_torques[target_joint] = np.abs(result.fun) 
            worst_case_configs[target_joint] = result.x
        else:
            print(f"Warning: Optimizer failed for Joint {target_joint + 1}: {result.message}")

    # --- REPORTING ---
    print("\n" + "="*50)
    print("WORST-CASE TORQUE ANALYSIS REPORT")
    print("="*50)
    for i in range(n_dof):
        print(f"\nJoint {i+1}:")
        print(f"  Max Absolute Torque: {max_torques[i]:.4f} Nm")
        print(f"  Occurs at Configuration (rad):")
        print(f"  {np.round(worst_case_configs[i], 4)}")
        
    return max_torques, worst_case_configs

# ==========================================
# SAFE EXECUTION BLOCK (Prevents Fork Bomb)
# ==========================================
if __name__ == '__main__':
    # 1. LOAD THE URDF
    urdf_file = r"Arm assembly.urdf"
    
    try:
        urdf = yourdfpy.URDF.load(urdf_file)
    except FileNotFoundError:
        print(f"❌ Error: Could not find '{urdf_file}'. Ensure it is in the same directory.")
        exit(1)

    # Extract moving joints but FILTER OUT parallel branches to enforce a serial chain
    moving_joints = [
        joint for joint in urdf.robot.joints 
        if joint.type in ['revolute', 'continuous', 'prismatic'] 
        and 'Jaw' not in joint.name  # <--- CRITICAL TOPOLOGY FIX
    ]
    n_dof = len(moving_joints)
    print(f"Dynamically parsed {n_dof} moving joints (filtered serial chain).")

    # --- TOPOLOGY VERIFICATION CHECK ---
    for i in range(1, n_dof):
        prev_child = moving_joints[i-1].child
        curr_parent = moving_joints[i].parent
        
        if prev_child != curr_parent:
            print(f"\n❌ FATAL TOPOLOGY BREAK:")
            print(f"Joint '{moving_joints[i-1].name}' outputs to link '{prev_child}'")
            print(f"But Joint '{moving_joints[i].name}' inputs from link '{curr_parent}'")
            print("This means there is an intermediate fixed link. Sequential parsing will fail!")
            exit(1)
            
    print("✅ Topology Verified: Perfect serial chain detected.")

    Mlist = []
    Slist_temp = []
    Glist = []
    joint_limits = []

    T_global = np.eye(4) # Start at the space frame (base)

    print(f"\nParsing {len(moving_joints)} moving joints from {urdf.robot.name}...")
    print("Executing Rigid Body Island Traversal to lump intermediate masses...\n")

    # ==========================================
    # 2. BUILD THE MATRICES & EXTRACT LIMITS
    # ==========================================
    for joint in moving_joints:
        # --- MLIST ---
        M_local = joint.origin 
        Mlist.append(M_local)
        
        # --- SLIST ---
        T_global = T_global @ M_local
        R_global, q_global = mr.TransToRp(T_global)
        local_axis = joint.axis
        omega_global = R_global @ local_axis
        
        if joint.type == 'prismatic':
            s_i = np.concatenate(([0, 0, 0], omega_global))
        else:
            s_i = mr.ScrewToAxis(q_global, omega_global, 0)
            
        Slist_temp.append(s_i)
        
        # --- GLIST (RIGID BODY ISLAND LUMPING) ---
        child_link_name = joint.child
        child_link = urdf.link_map[child_link_name]
        
        # Get the spatial inertia of the primary moving link
        G_main = create_G_matrix_from_urdf(child_link.inertial)

        # Search for ANY non-moving joints attached to this moving link (e.g. Servo motors, Grippers)
        attached_fixed_joints = [
            fj for fj in urdf.robot.joints 
            if fj.parent == child_link_name and fj not in moving_joints
        ]
        
        for fj in attached_fixed_joints:
            fj_link = urdf.link_map[fj.child]
            G_fj = create_G_matrix_from_urdf(fj_link.inertial)
            
            if np.any(G_fj):
                print(f"  [+] Lumping {fj_link.name} (mass: {fj_link.inertial.mass:.3f}kg) into {child_link_name}.")
                
                # Shift inertia from attached link frame to the parent moving link frame using Adjoint
                T_fj_to_parent = mr.TransInv(fj.origin)
                AdT = mr.Adjoint(T_fj_to_parent)
                G_fj_shifted = AdT.T @ G_fj @ AdT
                
                # Add shifted inertia to the existing G matrix for this island
                G_main = G_main + G_fj_shifted
                
        Glist.append(G_main)

        # --- JOINT LIMITS EXTRACTOR ---
        joint_limits.append((-np.pi, np.pi))

    Slist = np.column_stack(Slist_temp)

    # ==========================================
    # 2.5 TIP FRAME HANDLING (M_{N+1})
    # ==========================================
    # We must define the final end-effector tip frame to make len(Mlist) == n_dof + 1
    last_link_name = moving_joints[-1].child
    end_effector_joints = [
        joint for joint in urdf.robot.joints 
        if joint.parent == last_link_name and joint not in moving_joints
    ]

    if end_effector_joints:
        # Define the tip frame using the first found payload's origin
        T_last_to_ee = end_effector_joints[0].origin
        Mlist.append(T_last_to_ee)
    else:
        # Fallback if no explicit end effector link exists
        Mlist.append(np.eye(4))
        
    # ==========================================
    # 3. STATIC DYNAMICS VERIFICATION
    # ==========================================
    thetalist = np.zeros(n_dof)       
    dthetalist = np.zeros(n_dof)      
    ddthetalist = np.zeros(n_dof) 

    g = np.array([0, 0, -9.81])       
    Ftip = np.zeros(6)                

    try:
        tau = mr.InverseDynamics(thetalist, dthetalist, ddthetalist, g, Ftip, Mlist, Glist, Slist)
        resulting_ddthetalist = mr.ForwardDynamics(thetalist, dthetalist, tau, g, Ftip, Mlist, Glist, Slist)
        
        match_status = np.allclose(resulting_ddthetalist, ddthetalist, atol=1e-3)
        if match_status:
            print("\n✅ STATIC VERIFIED: Forward dynamics matched. Proceeding to Optimization...")
        else:
            print("\n❌ FAILED: Forward dynamics output diverged. Check spatial matrices.")
            exit(1)
            
    except Exception as e:
        print(f"Error calculating static dynamics: {e}")   
        exit(1)

    # ==========================================
    # 4. GLOBAL OPTIMIZATION FOR WORST-CASE TORQUE
    # ==========================================
    print("\nInitiating Global Optimization for Worst-Case Torques...")
    max_torques, worst_configs = find_worst_case_torques(
        Mlist, Glist, Slist, joint_limits, n_dof
    )