# SCARA Validation

Objective:
Extend the parser to mixed revolute-prismatic manipulators.

Robot:
RRPR SCARA

Features:
- Prismatic joint support
- Automatic chain extraction
- Automatic dynamics generation

Validation:
- Manual inverse dynamics comparison
- Gravity/Jacobian/Forward Dynamics verification

## Results

### CoppeliaSim Model
![SCARA](screenshots/coppeliasimtest.png)

### GList
![GList](screenshots/GList.png)

### MList
![MList](screenshots/MList.png)

### SList
![SList](screenshots/SList.png)

### Inverse Dynamics Validation
![ID](screenshots/ID_calc.png)

### Gravity Verification
![Gravity](screenshots/gravity_check.png)