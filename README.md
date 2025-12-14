# UR5e Inverse Kinematics Solver

A from-scratch MATLAB implementation of forward kinematics and Newton's method inverse kinematics for the Universal Robots UR5e 6-DOF collaborative robot. No robotics toolboxes used.

<img width="1183" height="622" alt="image" src="https://github.com/user-attachments/assets/3af48369-3ffb-480c-ad0e-ebfae354fb47" />


🎥 [Video Demo](https://drive.google.com/file/d/1OnpnlW_fe-pRKoMz0PPgpak4YGyb0VTS/view?usp=sharing)

## What This Project Does

The robot tracks a square trajectory (0.1m side length, 1mm resolution) in the XZ plane while maintaining fixed end-effector orientation. The IK solver successfully converges for all 400 waypoints with smooth joint motion.

## Key Implementation Details

**Forward Kinematics**
- Modified DH (Craig) convention with parameters from Williams (2024)
- Includes base frame offset and tool plate extension for accurate tool tip positioning

**Numerical Jacobian**
- Finite difference approach with δ = 10⁻⁶ perturbation
- Avoids analytical derivation errors; automatically correct if FK is correct

**Inverse Kinematics**
- Newton-Raphson method with pseudoinverse for singularity robustness
- Warm-starting from previous solution for trajectory continuity
- Joint angle wrapping to prevent unbounded accumulation

## Files

```
main.m                            # Combined script (run this)
dh_transform.m                    # DH parameter to transformation matrix
forward_kinematics.m              # Joint angles to end-effector pose
compute_jacobian.m                # Numerical 6×6 Jacobian
ik_solver.m                       # Newton-Raphson IK
generate_square_trajectory.m      # Waypoint generation
plot_robot_frame.m                # 3D visualization with RGB coordinate frames
```

## Usage

```matlab
% Run in MATLAB (R2020a or later, no toolboxes required)
run('ur5e_kinematics.m')
```

## References

1. Williams, R.L. II, "Universal Robot URe-Series Kinematics & Dynamics," Ohio University, 2024
2. [Universal Robots DH Parameters](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/)

---

**Ahmad Hassan** · Northeastern University · ME5250 Robotics · Fall 2025
