# PROFESSOR REVIEW PACKAGE

## Mathematical Modelling, Simulation and Analysis of a 3D X-Y Cart with an Inverted Spherical Pendulum

### Project Overview

This project investigates the nonlinear dynamics of a two-axis translating cart carrying an inverted spherical pendulum.

The cart moves independently along the horizontal X and Y directions. The pendulum is connected through a spherical joint and is stabilized using a Linear Quadratic Regulator (LQR).

The project combines mathematical modelling, MATLAB numerical simulation, Simscape Multibody modelling, feedback control, model validation and sensitivity analysis.

### Review Folder Guide

| Folder | Description |
|---|---|
| 01_Physical_System | Physical configuration, system components and parameters |
| 02_Mathematical_Model | Generalized coordinates, kinematics and equations of motion |
| 03_Simscape_Model | Simscape Multibody implementation |
| 04_Uncontrolled_Simulation | Open-loop response and energy behaviour |
| 05_LQR_Controller | LQR design, controller parameters and numerical verification |
| 06_Controlled_Simulation | Closed-loop stabilization and control-force results |
| 07_Model_Validation | Mathematical verification and MATLAB–Simscape comparison |
| 08_Advanced_Analysis | Sensitivity, robustness and stabilization-boundary analysis |
| 09_Interactive_Demonstration | MATLAB interactive demonstration |
| 10_Comparison_Results | Uncontrolled versus controlled plots and 3D animation |

### Main Project Results

- Developed a nonlinear mathematical model of the 3D X-Y cart and spherical pendulum.
- Derived and verified the equations of motion.
- Implemented the physical system using Simscape Multibody.
- Simulated uncontrolled and controlled system responses.
- Designed an eight-state LQR controller with two independent control inputs.
- Verified full controllability of the linearized system (rank 8 out of 8).
- Demonstrated stabilization from the selected initial condition of 5 degrees.
- Compared MATLAB mathematical simulation and Simscape simulation.
- Investigated system sensitivity and robustness under different initial conditions and physical parameters.
- Evaluated the stabilization boundary for the selected controller and actuator limits.

### Important Numerical Results

| Quantity | Result |
|---|---:|
| Cart mass | 2.0 kg |
| Pendulum bob mass | 0.5 kg |
| Pendulum length | 1.0 m |
| Gravity | 9.81 m/s² |
| Control inputs | X and Y forces |
| Controller | LQR |
| Maximum control force | ±30 N per axis |
| Initial inclination | 5° |
| Uncontrolled final inclination | 83.8006° |
| Controlled final inclination | Approximately 0° |
| Largest verified stabilizable inclination | 46.6° |

The stabilization boundary is an empirical result for the tested model, controller and actuator limits.

### Recommended Review Sequence

1. Understand the physical system and coordinate definitions.
2. Review the mathematical formulation and equations of motion.
3. Open the Simscape Multibody model.
4. Examine the uncontrolled simulation.
5. Understand the LQR controller design.
6. Examine the controlled stabilization results.
7. Review mathematical and Simscape validation.
8. Examine sensitivity and robustness analysis.
9. Run the interactive MATLAB demonstration.
10. Present the uncontrolled-versus-controlled comparison animation.

### Validation Scope

The project includes mathematical verification and simulation-based validation using MATLAB and Simscape Multibody.

No physical hardware experiment is claimed as completed. Experimental hardware implementation remains a possible future extension.

### Important Note

The original development files and simulation results are maintained separately from this Professor Review package. This folder contains selected copies of the important review materials and presentation outputs.