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
# Defined for a 4-DOF SCARA Robot (Revolute, Revolute, Prismatic, Revolute)
# Notice the explicit 'type' key to dictate screw mathematics.
joint_data = [
    {'type': 'revolute',  'xyz': [0.0, 0.0, 0.2], 'rpy': [0.0, 0.0, 0.0], 'axis': [0, 0, 1]}, # J1 (Base to Link 1)
    {'type': 'revolute',  'xyz': [0.3, 0.0, 0.0], 'rpy': [0.0, 0.0, 0.0], 'axis': [0, 0, 1]}, # J2 (Link 1 to Link 2)
    {'type': 'prismatic', 'xyz': [0.25, 0.0, 0.0], 'rpy': [0.0, 0.0, 0.0], 'axis': [0, 0, 1]}, # J3 (Link 2 to Link 3 Z-axis drop)
    {'type': 'revolute',  'xyz': [0.0, 0.0, 0.0], 'rpy': [0.0, 0.0, 0.0], 'axis': [0, 0, 1]}, # J4 (Link 3 to Wrist/EE)
]

Mlist = []
for data in joint_data:
    R = rpy_to_R(*data['rpy'])
    p = np.array(data['xyz'])
    Mlist.append(mr.RpToTrans(R, p))

# End Effector Tool Center Point (TCP)
# Mlist must contain N+1 matrices. The final matrix is the transform 
# from the last joint frame to the End-Effector frame.
M_4_ee = mr.RpToTrans(np.eye(3), np.array([0.0, 0.0, 0.0])) # Assuming a 10cm gripper
Mlist.append(M_4_ee)

# ==========================================
# 2. BUILD GLIST (Spatial Inertias)
# ==========================================
# Values taken directly from scara_robot.urdf

Glist = [
    # link1
    create_G_matrix(
        mass=2.0,
        ixx=0.01,
        iyy=0.05,
        izz=0.05,
        com_xyz=[0.15, 0.0, 0.0]
    ),

    # link2
    create_G_matrix(
        mass=1.5,
        ixx=0.01,
        iyy=0.03,
        izz=0.03,
        com_xyz=[0.125, 0.0, 0.0]
    ),

    # link3
    create_G_matrix(
        mass=0.5,
        ixx=0.005,
        iyy=0.005,
        izz=0.001,
        com_xyz=[0.0, 0.0, 0.0]
    ),

    # tool0
    create_G_matrix(
        mass=0.2,
        ixx=0.001,
        iyy=0.001,
        izz=0.001,
        com_xyz=[0.0, 0.0, 0.0]
    )
]

# ==========================================
# 3. BUILD SLIST (Screw Axes in Space Frame)
# ==========================================
Slist_temp = []
T_global = np.eye(4)

for i in range(len(joint_data)):
    # Calculate global pose of the joint origin: T_0i = M_01 * M_12 * ...
    T_global = T_global @ Mlist[i]
    R_global, q_global = mr.TransToRp(T_global)
    
    # Transform local axis into global space
    local_axis = np.array(joint_data[i]['axis'])
    global_axis = R_global @ local_axis
    
    # Generate spatial screw based on kinematic joint type
    if joint_data[i]['type'] == 'revolute':
        # Pure rotation (Pitch h = 0)
        omega = global_axis
        v = -np.cross(omega, q_global)
        Slist_temp.append(np.concatenate((omega, v)))
        
    elif joint_data[i]['type'] == 'prismatic':
        # Pure translation (Pitch h = infinity)
        omega = np.array([0.0, 0.0, 0.0])
        v = global_axis
        Slist_temp.append(np.concatenate((omega, v)))

# Convert list of vectors to 6 x N matrix expected by Modern Robotics
Slist = np.column_stack(Slist_temp)

# ==========================================
# 4. PRINT MATRICES (MLIST, GLIST, SLIST)
# ==========================================
np.set_printoptions(suppress=True, precision=4)

print("\n==========================================")
print("EXTRACTED MATRICES (4-DOF SCARA)")
print("==========================================\n")

print("--- Mlist (Link Frames) ---")
for i, M in enumerate(Mlist):
    if i == len(Mlist) - 1:
        print(f"M_EE:\n{M}\n")
    else:
        print(f"M_{i}:\n{M}\n")

print("--- Glist (Spatial Inertias) ---")
for i, G in enumerate(Glist):
    print(f"G_{i}:\n{G}\n")

print("--- Slist (Screw Axes in Space Frame) ---")
print(f"Slist:\n{Slist}\n")


# ==========================================
# 5. EXECUTE INVERSE DYNAMICS
# ==========================================
print("==========================================")
print("INVERSE DYNAMICS CALCULATION")
print("==========================================\n")

# State definition for a 4-DOF robot. 
# thetalist[2] is a translation distance (meters), not an angle (rad).
thetalist = np.array([np.deg2rad(30),
    np.deg2rad(-20),
    -0.05,
    np.deg2rad(15)])      
dthetalist = np.array([    0.0,
    0.0,
    0.0,
    0.0])         
ddthetalist = np.array([ 0.0,
    0.0,
    0.0,
    0.0])        

g = np.array([0.0, 0.0, -9.81])                           
Ftip = np.zeros(6)                                        

# Calculate required joint forces/torques
tau = mr.InverseDynamics(thetalist, dthetalist, ddthetalist, g, Ftip, Mlist, Glist, Slist)

print("Required Joint Torques/Forces (Tau) for the specified state:")
print(repr(tau))
print("\n* Note: tau[2] represents linear Force (Newtons) for the Prismatic joint, not Torque (Nm).")

# =====================================================
# GRAVITY FORCES CHECK
# =====================================================
print("\n" + "="*50)
print("GRAVITY FORCES CHECK")
print("="*50)

tau_g = mr.GravityForces(thetalist, g, Mlist, Glist, Slist)

print("GravityForces():")
print(repr(tau_g))

print("\nDifference (Tau - GravityForces):")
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

# ==========================================
# 6. VERIFY WITH FORWARD DYNAMICS
# ==========================================
print("\n==========================================")
print("FORWARD DYNAMICS VERIFICATION")
print("==========================================\n")

try:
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
    
    print("Target Accelerations (Input)    :", np.round(ddthetalist, 3))
    print("Resulting Accelerations (Output):", np.round(resulting_ddthetalist, 3))
    
    match_status = np.allclose(resulting_ddthetalist, ddthetalist, atol=1e-3)
    print(f"\nCalculated Torques perfectly match requested state: {match_status}")

except Exception as e:
    print(f"Error calculating Forward Dynamics: {e}")
    