# Maximum Torque Search Results

Objective:
Determine worst-case joint torques for the RoboManipal 5-DOF manipulator.

Method:
- Parse URDF automatically
- Generate Mlist, Glist and Slist
- Evaluate inverse dynamics across joint configurations
- Search configuration space for maximum joint torques

Outcome:
Successfully identified maximum-torque configurations and corresponding joint torques for all joints.

Application:
Motor and gearbox selection.