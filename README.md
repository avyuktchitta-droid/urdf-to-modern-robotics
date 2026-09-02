# URDF-to-Modern-Robotics Dynamics Pipeline

A robotics dynamics pipeline developed to automatically convert URDF robot descriptions into Modern Robotics representations and perform inverse dynamics analysis for torque estimation, actuator sizing, and dynamic verification.

The project began as an effort to automate the extraction of Modern Robotics parameters from URDF files and evolved into a complete workflow for validating robot dynamics models and analyzing custom manipulators. The final application was the dynamic analysis of a custom 5-DOF manipulator developed by RoboManipal, where the framework was used to identify worst-case joint torque requirements for motor selection.

---

## Motivation

Modern Robotics provides powerful algorithms for robot kinematics and dynamics but requires robot models to be represented using:

- Home Configuration Matrices (Mlist)
- Spatial Inertia Matrices (Glist)
- Screw Axes (Slist)

Most robot models, however, are available as URDF files generated from CAD software.

This project automates the conversion from URDF to Modern Robotics representations and validates the resulting models through inverse dynamics, gravity compensation, Jacobian verification, and forward dynamics tests.

A key design principle throughout the project was **independent verification**.

For every robot platform studied, an automatic URDF-to-Modern-Robotics pipeline was developed alongside a manually constructed dynamics model. These manual models served as reference implementations against which the automatically generated Mlist, Glist, Slist, and torque calculations could be verified.

The ultimate goal was to determine maximum joint torques for a custom RoboManipal manipulator and support actuator selection decisions.

---

## Key Capabilities

- Automatic extraction of Mlist, Glist, and Slist from URDF files
- Support for revolute and prismatic joints
- Automatic serial-chain extraction
- Spatial inertia transformation from URDF inertial properties
- Inverse dynamics analysis using Modern Robotics
- Independent manual verification of generated models
- Validation against UR5 and SCARA manipulators
- Maximum-torque search for actuator sizing
- Payload and end-effector load modeling

---

# Project Evolution & Validation Strategy

The project was developed in three major stages. Each stage follows the same validation philosophy:

```text
Automatic URDF Parser
          ↓
Modern Robotics Model
          ↓
Dynamics Results

          ↕ Validation

Manual Reconstruction
          ↓
Independent Dynamics Model
          ↓
Dynamics Results
```

Agreement between the manually constructed model and the automatically generated model was used as the primary verification criterion before extending the framework further.

---

## Phase 1 – UR5 Validation

### Objective

Validate automatic extraction of Modern Robotics parameters from a known industrial manipulator.

### Robot

- Universal Robots UR5

### Validation Approach

Two independent implementations were developed:

1. Automatic URDF Parser
2. Manual Dynamics Reconstruction

The manually constructed UR5 model used inertial properties, screw axes, and kinematic parameters extracted from the URDF and served as a reference implementation against which the automatic parser could be verified.

### Features

- Automatic Mlist generation
- Automatic Glist generation
- Automatic Slist generation
- Manual dynamics verification
- Inverse Dynamics computation
- Gravity Forces verification
- Jacobian verification
- Forward Dynamics verification

### Outcome

Successful validation demonstrated that URDF-derived Modern Robotics representations could reproduce expected dynamic behavior on a well-characterized industrial robot.

---

## Phase 2 – SCARA Validation

### Objective

Extend the framework to manipulators containing both revolute and prismatic joints.

### Robot

- SCARA Manipulator (RRPR Configuration)

### Validation Approach

A complete manual SCARA dynamics model was developed independently and compared against the automatic URDF-generated model.

This stage specifically verified:

- Prismatic joint handling
- Mixed-joint screw-axis generation
- Spatial inertia construction
- Gravity-force consistency
- Dynamics consistency between manual and automatic models

### Features

- Mixed revolute-prismatic joint support
- Automatic kinematic chain extraction
- Rigid-body island handling
- Automatic dynamics model generation
- Manual dynamics verification

### Outcome

The framework was successfully extended beyond purely revolute manipulators and validated on mixed-joint architectures.

---

## Phase 3 – RoboManipal 5-DOF Manipulator

### Objective

Apply the validated framework to a custom manipulator designed and developed by RoboManipal.

### Robot

- Custom 5-DOF Manipulator
- CAD-generated URDF workflow

### Validation Approach

The RoboManipal manipulator was first analyzed using an independently constructed manual dynamics model.

Once agreement between the manual model and automatic parser was established, the framework was extended to perform configuration-space searches for worst-case torque identification.

### Features

- Automatic URDF parsing
- Automatic Mlist generation
- Automatic Glist generation
- Automatic Slist generation
- Manual torque verification
- Inverse Dynamics analysis
- Payload modeling
- End-effector load modeling
- Configuration-space search
- Maximum torque identification

### Outcome

The resulting torque values were used to identify high-load configurations and support actuator sizing decisions for the physical robot.

---

# Verification Philosophy

Every major stage of the project contains both:

```text
Automatic Model Generation
```

and

```text
Independent Manual Verification
```

This redundancy was intentional.

The manual models provide a reference implementation against which the URDF parser can be validated, reducing the risk of silently generating incorrect:

- Screw axes
- Spatial inertias
- Home configuration matrices
- Dynamic models

This methodology was applied to:

- UR5 Industrial Manipulator
- SCARA Manipulator
- RoboManipal 5-DOF Manipulator

before using generated models for engineering design decisions.

---

## Maximum Torque Analysis Workflow

The final evolution of the project focused on actuator sizing for the RoboManipal manipulator.

### Workflow

```text
CAD Model
    ↓
URDF Export
    ↓
Automatic Dynamics Extraction
    ↓
Modern Robotics Model
    ↓
Inverse Dynamics
    ↓
Configuration-Space Search
    ↓
Worst-Case Torque Identification
    ↓
Motor Selection
```

### Included Effects

- Link masses
- Link inertias
- Center-of-mass offsets
- Servo mass lumping
- Gripper mass lumping
- Payload loading
- Gravity loading

The final implementation searched the manipulator configuration space to identify maximum joint torques rather than evaluating dynamics at a single pose.

---

## Repository Structure

```text
URDF-to-Modern-Robotics-Dynamics-Pipeline/
│
├── common/
│   ├── G_matrix_adj.py
│   └── rpy_to_R.py
│
├── ur5_validation/
│   ├── urdf_torque_parser.py
│   └── manual_torque_verification.py
│
├── scara_validation/
│   ├── SCARA_automatic_URDF_parser.py
│   └── Manual_torque_calculations_SCARA.py
│
├── robomanipal_5dof/
│   ├── urdf_torque_parser.py
│   ├── manual_torque_verification_5dof.py
│   └── maximum_torque_search.py
│
└── README.md
```

---

## Validation Methodology

For each robot:

1. Parse URDF model
2. Generate Mlist
3. Generate Glist
4. Generate Slist
5. Compute inverse dynamics
6. Verify gravity compensation
7. Verify Jacobian calculations
8. Verify forward dynamics consistency
9. Compare against independent manual model

Only after agreement between manual and automatic models was established was the framework extended to the next stage.

---

## Key Engineering Challenges

### Spatial Inertia Transformation

URDF inertia tensors are specified in the center-of-mass frame, while Modern Robotics requires spatial inertia matrices referenced to the link frame.

The project implements spatial inertia transformation using adjoint transformations to correctly map inertial properties between frames.

### Kinematic Chain Extraction

Real-world URDFs often contain:

- Fixed joints
- Intermediate links
- Branches
- Tool attachments

The framework automatically extracts the serial kinematic chain while handling rigid-body islands and fixed-link structures.

### Mixed Joint Architectures

Support was extended from purely revolute manipulators to mixed revolute-prismatic systems through the SCARA validation stage.

### Independent Dynamics Verification

A manual dynamics model was developed for every robot studied. This allowed automatic model generation to be validated against an independently constructed reference implementation.

### Configuration-Space Torque Analysis

Rather than evaluating torques at a single pose, the framework was extended to search across joint configurations and identify worst-case loading conditions.

---

## Results

The framework successfully:

- Generated Modern Robotics representations from URDF models
- Automatically extracted Mlist, Glist, and Slist
- Validated dynamics on UR5 and SCARA manipulators
- Verified automatic models against manual implementations
- Applied the workflow to a custom RoboManipal manipulator
- Identified maximum-torque configurations for all joints
- Produced actuator-sizing data for engineering design decisions

---

## Future Work

- Workspace-wide torque heatmaps
- Dynamic trajectory analysis
- Payload capacity estimation
- Automated motor selection
- ROS 2 integration
- MuJoCo validation
- Gazebo validation
- Collision-aware configuration search
- Automated design-space exploration

---

## Dependencies

- Python 3.x
- NumPy
- SciPy
- Modern Robotics
- yourdfpy

---

## Acknowledgements

This project builds upon the algorithms presented in:

**Kevin M. Lynch and Frank C. Park**

*Modern Robotics: Mechanics, Planning, and Control*

The final stage of the project was developed for the dynamic analysis and actuator sizing of a custom RoboManipal 5-DOF manipulator.