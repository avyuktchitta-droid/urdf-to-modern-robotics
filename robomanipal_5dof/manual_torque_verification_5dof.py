import numpy as np
import modern_robotics as mr
from scipy.optimize import differential_evolution
import warnings

# Import your existing helper functions directly
import sys
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parent.parent / "common"))
from rpy_to_R import rpy_to_R
from G_matrix_adj import create_G_matrix

# ==========================================
# 1. OPTIMIZATION FUNCTIONS (MULTIPROCESSING)
# ==========================================

def objective_function(thetalist, target_joint, dthetalist, ddthetalist, g, Ftip, Mlist, Glist, Slist):
    """Global objective function required for multiprocessing pickling."""
    tau = mr.InverseDynamics(thetalist, dthetalist, ddthetalist, g, Ftip, Mlist, Glist, Slist)
    return -np.abs(tau[target_joint])

def find_worst_case_torques(Mlist, Glist, Slist, joint_limits, n_dof):
    """
    Finds the maximum absolute torque for each joint using global optimization.
    """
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
        
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            # Run Differential Evolution with CPU Multiprocessing enabled
            result = differential_evolution(
                objective_function, 
                bounds=joint_limits, 
                args=extra_args,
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
        print(f"  Occurs at Configuration (deg):")
        print(f"  {np.round(np.degrees(worst_case_configs[i]), 2)}")
        
    return max_torques, worst_case_configs

# ==========================================
# MAIN EXECUTION BLOCK 
# ==========================================
if __name__ == '__main__':
    # ==========================================
    # 2. BUILD MLIST (Link Frames at Home Position)
    # ==========================================
    joint_origins = [
        {'xyz': [0.0449004801259557, 0.0868267150046267, 0.0637999999999999], 'rpy': [0.0, 0.0, 0.0]},                     
        {'xyz': [0.0493654257105637, 0.0629674380302429, 0.096866312640014], 'rpy': [0.0, 0.0, 0.0]},              
        {'xyz': [-0.103732424565314, 0.113189876654373, 0.329398520337856], 'rpy': [0.0, 0.0, 0.0]},                    
        {'xyz': [-0.0306704345159941, -0.00730256793120321, 0.248759002564197], 'rpy': [0.0, 0.0, 0.0]},              
        {'xyz': [0.0451108574413477, 0.146278866291653, 0.0498156970108239], 'rpy': [0.0, 0.0, 0.0]},                        
        {'xyz': [0.0, 0.0, 0.0], 'rpy': [0.0, 0.0, 0.0]}               
    ]

    Mlist = []
    for orig in joint_origins:
        R = rpy_to_R(*orig['rpy'])
        p = np.array(orig['xyz'])
        Mlist.append(mr.RpToTrans(R, p))

    # ==========================================
    # 3. BUILD GLIST (Spatial Inertias)
    # ==========================================
    Glist = [
        create_G_matrix(0.27112, 0.00049452, 0.00052665, 0.00027559, com_xyz=[0.010467, 0.013004, 0.088751], ixy=7.7145E-05, ixz=-1.0909E-05, iyz=-1.3229E-05),
        create_G_matrix(0.61536, 0.0046107, 0.0049442, 0.0013495, com_xyz=[-0.061869, 0.075104, 0.20824], ixy=0.00049401, ixz=0.0014268, iyz=-0.00098735),
        create_G_matrix(0.467, 0.0072067, 0.0072032, 0.00064893, com_xyz=[-0.06342, -0.06045, 0.144], ixy=8.0524E-05, ixz=0.00024356, iyz=-0.00050382),
        create_G_matrix(0.40628, 0.00076078, 0.00061367, 0.00077657, com_xyz=[0.054018, 0.074579, 0.0044181], ixy=-7.6854E-05, ixz=-3.384E-05, iyz=-3.5534E-05),
        create_G_matrix(0.25255, 0.00028322, 0.00025897, 0.00031054, com_xyz=[-0.046605, 0.037704, 0.05125], ixy=-5.0632E-05, ixz=-4.1197E-05, iyz=3.6631E-05)
    ]

    # ==========================================
    # 3.5 LUMP SERVO AND END EFFECTOR INERTIAS
    # ==========================================
    
    # --- SERVO 2 (Lumped into Link 1 / Glist[0]) ---
    G_servo2 = create_G_matrix(
        0.0566, 9.3013E-06, 9.5691E-06, 3.6354E-06, 
        com_xyz=[-0.037917, -0.048865, -0.011476], 
        ixy=6.3736E-07, ixz=2.0617E-08, iyz=2.5412E-08
    )
    T_L1_S2 = mr.RpToTrans(np.eye(3), np.array([0.0493654257105637, 0.0629674380302429, 0.096866312640014]))
    AdT_S2_L1 = mr.Adjoint(mr.TransInv(T_L1_S2))
    Glist[0] = Glist[0] + AdT_S2_L1.T @ G_servo2 @ AdT_S2_L1

    # --- SERVO 3 (Lumped into Link 2 / Glist[1]) ---
    G_servo3 = create_G_matrix(
        0.40, 1.8731E-05, 2.0475E-05, 1.4378E-05, 
        com_xyz=[0.01695, 0.022039, -5.5592E-06], 
        ixy=4.278E-06, ixz=-1.2789E-08, iyz=1.5232E-08
    )
    T_L2_S3 = mr.RpToTrans(np.eye(3), np.array([-0.103732424565314, 0.113189876654373, 0.329398520337856]))
    AdT_S3_L2 = mr.Adjoint(mr.TransInv(T_L2_S3))
    Glist[1] = Glist[1] + AdT_S3_L2.T @ G_servo3 @ AdT_S3_L2

    # --- SERVO 4 (Lumped into Link 3 / Glist[2]) ---
    G_servo4 = create_G_matrix(
        0.0566, 1.017E-05, 9.1345E-06, 1.279E-05, 
        com_xyz=[-0.035011, -0.043386, -0.0053534], 
        ixy=-2.4648E-06, ixz=-3.7379E-08, iyz=3.0344E-08
    )
    T_L3_S4 = mr.RpToTrans(np.eye(3), np.array([-0.0306704345159941, -0.00730256793120321, 0.248759002564197]))
    AdT_S4_L3 = mr.Adjoint(mr.TransInv(T_L3_S4))
    Glist[2] = Glist[2] + AdT_S4_L3.T @ G_servo4 @ AdT_S4_L3

    # --- SERVO 5 (Lumped into Link 4 / Glist[3]) ---
    G_servo5 = create_G_matrix(
        0.0566, 1.0331E-05, 9.2406E-06, 1.2524E-05, 
        com_xyz=[0.038775, -0.024837, -0.04034], 
        ixy=-2.5954E-06, ixz=2.4118E-07, iyz=-1.9579E-07
    )
    T_L4_S5 = mr.RpToTrans(np.eye(3), np.array([0.0451108574413477, 0.146278866291653, 0.0498156970108239]))
    AdT_S5_L4 = mr.Adjoint(mr.TransInv(T_L4_S5))
    Glist[3] = Glist[3] + AdT_S5_L4.T @ G_servo5 @ AdT_S5_L4

    # --- SERVO 6 (Lumped into Link 5 / Glist[4]) ---
    G_servo6 = create_G_matrix(
        0.0566, 6.7468E-06, 6.3087E-06, 7.1598E-06, 
        com_xyz=[-0.090605, 0.05969, 0.091234], 
        ixy=-1.0393E-06, ixz=-1.1888E-06, iyz=1.0232E-06
    )
    # S6 origin is xyz="0 0 0" rpy="0 0 0" relative to Link5. No Adjoint shift needed.
    Glist[4] = Glist[4] + G_servo6

    # --- GRIPPERS (Lumped into Link 5 / Glist[4]) ---
    G_gripper1 = create_G_matrix(
        0.010435, 1.5973E-06, 1.4241E-06, 1.1977E-06, 
        com_xyz=[-0.093409, 0.10004, 0.11443], 
        ixy=1.2207E-08, ixz=-4.4667E-08, iyz=-4.2738E-07
    )
    G_gripper2 = create_G_matrix(
        0.010435, 9.3972E-07, 1.7365E-06, 1.6032E-06, 
        com_xyz=[-0.11445, 0.067851, 0.11884], 
        ixy=1.0993E-07, ixz=1.6137E-07, iyz=-8.2135E-08
    )
    # Jaws origin is xyz="0 0 0" rpy="0 0 0" relative to Link5. No Adjoint shift needed.
    Glist[4] = Glist[4] + G_gripper1 + G_gripper2

    # ==========================================
    # 4. BUILD SLIST (Screw Axes in Space Frame)
    # ==========================================
    local_axes = [
        np.array([0, 0, 1]), 
        np.array([-0.630262183348092, -0.776382367291591, 0]), 
        np.array([-0.630262183347273, -0.776382367292257, 0]), 
        np.array([0.630262183347272, 0.776382367292258, 0]), 
        np.array([0.585345065095927, -0.475179337246353, -0.656944253511637])  
    ]

    Slist_temp = []
    T_global = np.eye(4) 
    for i in range(5):
        T_global = T_global @ Mlist[i]
        R_global, q_global = mr.TransToRp(T_global)
        omega_global = R_global @ local_axes[i]
        Slist_temp.append(mr.ScrewToAxis(q_global, omega_global, 0))

    Slist = np.column_stack(Slist_temp)

    # ==========================================
    # 5. PRINT MATRICES
    # ==========================================
    np.set_printoptions(suppress=True, precision=4)
    print("\n==========================================")
    print("EXTRACTED MATRICES")
    print("==========================================\n")
    for i, M in enumerate(Mlist): print(f"M_{i}:\n{M}\n")
    for i, G in enumerate(Glist): print(f"G_{i}:\n{G}\n")
    print(f"Slist:\n{Slist}\n")

    # ==========================================
    # 6. STATIC INVERSE DYNAMICS CALCULATION
    # ==========================================
    print("==========================================")
    print("STATIC INVERSE DYNAMICS CALCULATION")
    print("==========================================\n")
    thetalist = np.array([0, 0, 0, 0, 0])      
    dthetalist = np.array([0.5, 0.5, 0.5, 0.5, 0.5])
    ddthetalist = np.array([0.5, 0.5, 0.5, 0.5, 0.5])    
    g = np.array([0.0, 0.0, -9.81])                           
    Ftip = np.zeros(6)                                        
    
    tau = mr.InverseDynamics(thetalist, dthetalist, ddthetalist, g, Ftip, Mlist, Glist, Slist)
    print("Required Joint Torques (Tau) for the specified state:")
    print(repr(tau))

    tau_g = mr.GravityForces(thetalist, g, Mlist, Glist, Slist)
    print("\nGravityForces():")
    print(repr(tau_g))

    # ==========================================
    # 7. VERIFY WITH FORWARD DYNAMICS
    # ==========================================
    print("\n==========================================")
    print("FORWARD DYNAMICS VERIFICATION")
    print("==========================================\n")
    try:
        resulting_ddthetalist = mr.ForwardDynamics(
            thetalist, dthetalist, tau, g, Ftip, Mlist, Glist, Slist
        )
        print("Target Accelerations (Input)    :", np.round(ddthetalist, 3))
        print("Resulting Accelerations (Output):", np.round(resulting_ddthetalist, 3))
        match_status = np.allclose(resulting_ddthetalist, ddthetalist, atol=1e-3)
        print(f"\nCalculated Torques perfectly match requested state: {match_status}")
    except Exception as e:
        print(f"Error calculating Forward Dynamics: {e}")

    # ==========================================
    # 8. MAXIMUM TORQUE OPTIMIZATION
    # ==========================================
    n_dof = np.shape(Slist)[1]
    joint_limits = [(-np.pi, np.pi)] * n_dof

    print("\n==========================================")
    print("MAXIMUM TORQUE OPTIMIZATION")
    print("==========================================\n")
    print(f"Initiating Global Optimization across {n_dof} joints for Worst-Case Torques...")

    max_torques, worst_configs = find_worst_case_torques(
        Mlist, Glist, Slist, joint_limits, n_dof
    )