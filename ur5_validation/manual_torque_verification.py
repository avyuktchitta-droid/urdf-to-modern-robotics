import numpy as np
import modern_robotics as mr
import sys
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parent.parent / "common"))
from rpy_to_R import rpy_to_R
from G_matrix_adj import create_G_matrix
# ==========================================
# 1. BUILD MLIST (Link Frames at Home Position)
# ==========================================
# Extracted from <joint> <origin> tags in URDF
joint_origins = [
    {'xyz': [0.0, 0.0, 0.089159], 'rpy': [0.0, 0.0, 0.0]},                     # M_01 (Joint 1)
    {'xyz': [0.0, 0.13585, 0.0], 'rpy': [0.0, 1.570796325, 0.0]},              # M_12 (Joint 2)
    {'xyz': [0.0, -0.1197, 0.425], 'rpy': [0.0, 0.0, 0.0]},                    # M_23 (Joint 3)
    {'xyz': [0.0, 0.0, 0.39225], 'rpy': [0.0, 1.570796325, 0.0]},              # M_34 (Joint 4)
    {'xyz': [0.0, 0.093, 0.0], 'rpy': [0.0, 0.0, 0.0]},                        # M_45 (Joint 5)
    {'xyz': [0.0, 0.0, 0.09465], 'rpy': [0.0, 0.0, 0.0]},                      # M_56 (Joint 6)
    {'xyz': [0.0, 0.0823, 0.0], 'rpy': [-1.570796325, 0.0, 0.0]}               # M_6ee (EE Fixed Joint)
]

Mlist = []
for orig in joint_origins:
    R = rpy_to_R(*orig['rpy'])
    p = np.array(orig['xyz'])
    Mlist.append(mr.RpToTrans(R, p))

# ==========================================
# 2. BUILD GLIST (Spatial Inertias)
# ==========================================
# Extracted from <link> <inertial> tags
Glist = [
    # Link 1 (CoM is at origin)
    create_G_matrix(3.7, 0.010267, 0.010267, 0.00666),
    # Link 2 (CoM has Z offset of 0.28)
    create_G_matrix(8.393, 0.22689, 0.22689, 0.015107, com_xyz=[0, 0, 0.28]),
    # Link 3 (CoM has Z offset of 0.25)
    create_G_matrix(2.275, 0.04944, 0.04944, 0.004095, com_xyz=[0, 0, 0.25]),
    # Link 4
    create_G_matrix(1.219, 0.11117, 0.11117, 0.21942),
    # Link 5
    create_G_matrix(1.219, 0.11117, 0.11117, 0.21942),
    # Link 6
    create_G_matrix(0.1879, 0.017136, 0.017136, 0.033822)
]

# ==========================================
# 3. BUILD SLIST (Screw Axes in Space Frame)
# ==========================================
# Local axes from <joint> <axis> tags
local_axes = [
    np.array([0, 0, 1]), # J1
    np.array([0, 1, 0]), # J2
    np.array([0, 1, 0]), # J3
    np.array([0, 1, 0]), # J4
    np.array([0, 0, 1]), # J5
    np.array([0, 1, 0])  # J6
]

Slist_temp = []
T_global = np.eye(4) # Start at space frame {0}

for i in range(6):
    # Calculate global pose of the joint origin: T_0i = M_01 * M_12 * ...
    T_global = T_global @ Mlist[i]
    
    # Extract global Rotation and global position (q)
    R_global, q_global = mr.TransToRp(T_global)
    
    # Global rotation axis omega = R_global * local_axis
    omega_global = R_global @ local_axes[i]
    
    # Create the normalized screw axis. h=0 for revolute joints.
    Slist_temp.append(mr.ScrewToAxis(q_global, omega_global, 0))

# Convert list of arrays to 6 x n matrix expected by Modern Robotics
Slist = np.column_stack(Slist_temp)

# ==========================================
# 4. PRINT MATRICES (MLIST, GLIST, SLIST)
# ==========================================
# Suppress scientific notation and round to 4 decimals for clean terminal output
np.set_printoptions(suppress=True, precision=4)

print("\n==========================================")
print("EXTRACTED MATRICES")
print("==========================================\n")

print("--- Mlist (Link Frames) ---")
for i, M in enumerate(Mlist):
    print(f"M_{i}:\n{M}\n")

print("--- Glist (Spatial Inertias) ---")
for i, G in enumerate(Glist):
    print(f"G_{i}:\n{G}\n")

print("--- Slist (Screw Axes in Space Frame) ---")
# Slist is already a single 6xN numpy array
print(f"Slist:\n{Slist}\n")


# ==========================================
# 5. EXECUTE INVERSE DYNAMICS
# ==========================================
print("==========================================")
print("INVERSE DYNAMICS CALCULATION")
print("==========================================\n")

# Define a test state for the robot (Feel free to change these for dynamic testing)
thetalist = np.array([0, 0, 0, 0, 0, 0])      # Current joint angles (rad)
dthetalist = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])     # Current joint velocities (rad/s)
ddthetalist = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])    # Target joint accelerations (rad/s^2)

# Environmental parameters
g = np.array([0.0, 0.0, -9.81])                           # Gravity vector
Ftip = np.zeros(6)                                        # Wrench at end-effector

# Calculate required joint torques
tau = mr.InverseDynamics(thetalist, dthetalist, ddthetalist, g, Ftip, Mlist, Glist, Slist)

print("Required Joint Torques (Tau) for the specified state:")
print(repr(tau))

# =====================================================
# GRAVITY FORCES CHECK
# =====================================================

print("\n" + "="*50)
print("GRAVITY FORCES CHECK")
print("="*50)

tau_g = mr.GravityForces(
    thetalist,
    g,
    Mlist,
    Glist,
    Slist
)

print("GravityForces():")
print(repr(tau_g))

print("\nDifference:")
print(repr(tau - tau_g))

# =====================================================
# SPACE JACOBIAN CHECK
# =====================================================

print("\n" + "="*50)
print("SPACE JACOBIAN CHECK")
print("="*50)

Js = mr.JacobianSpace(Slist, thetalist)

np.set_printoptions(precision=6, suppress=True)

print("Jacobian Space:")
print(Js)

print("\nJoint 2 column:")
print(Js[:,1])

print("\nJoint 3 column:")
print(Js[:,2])

print("\nJoint 4 column:")
print(Js[:,3])

print("\nDifference J2 - J3:")
print(Js[:,1] - Js[:,2])


# ==========================================
# 6. VERIFY WITH FORWARD DYNAMICS
# ==========================================
print("\n==========================================")
print("FORWARD DYNAMICS VERIFICATION")
print("==========================================\n")

try:
    # mr.ForwardDynamics calculates the resulting joint accelerations (ddthetalist)
    # We feed it the exact 'tau' we just calculated to see if it generates our initial target
    resulting_ddthetalist = mr.ForwardDynamics(
        thetalist, 
        dthetalist, 
        tau, 
        g, 
        Ftip, 
        Mlist, 
        Glist, 
        Slist
    )
    
    # Print the requested vs resulting accelerations side-by-side
    print("Target Accelerations (Input)    :", np.round(ddthetalist, 3))
    print("Resulting Accelerations (Output):", np.round(resulting_ddthetalist, 3))
    
    # Verify if the calculated torques produce the originally requested acceleration
    match_status = np.allclose(resulting_ddthetalist, ddthetalist, atol=1e-3)
    print(f"\nCalculated Torques perfectly match requested state: {match_status}")

except Exception as e:
    print(f"Error calculating Forward Dynamics: {e}")