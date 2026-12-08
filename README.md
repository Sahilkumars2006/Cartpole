# 3D X-Y Cart with an Inverted Spherical Pendulum

Nonlinear mathematical modelling, MATLAB/Simulink/Simscape Multibody simulation, dynamic sensitivity analysis, and LQR stabilization of a **three-dimensional inverted spherical pendulum** mounted on a two-axis translating cart.

![Uncontrolled vs Controlled 3D Comparison](Professor_Review/Improved_Figures/Improved_Uncontrolled_Controlled_Comparison.png)

---

## Overview

Unlike a planar cart-pole, this system allows the cart to translate independently along both horizontal axes ($x, y$) while the pendulum rod—attached via an ideal spherical joint—moves in 3D space (inclination $\theta$, azimuth $\phi$). The project spans 12 structured phases covering symbolic derivation, constrained Cartesian formulation, Simulink and Simscape Multibody implementations, three-model cross-validation, global sensitivity analysis, LQR controller design with actuator saturation, robustness and stabilization-boundary characterization, and an interactive real-time MATLAB simulator.

### Key Capabilities & Highlights

- **4-DOF Nonlinear Dynamics:** Derived via Euler–Lagrange equations in angular coordinates $q = [x, y, \theta, \phi]^T$ and verified symbolically (`Phase_3_Verification/verify_spherical_pendulum.m`).
- **Singularity-Free Cartesian Formulation:** 10-state constrained Cartesian formulation $z_c = [x, y, X, Y, Z, \dot{x}, \dot{y}, \dot{X}, \dot{Y}, \dot{Z}]^T$ with algebraic rod-length constraint $(X-x)^2 + (Y-y)^2 + Z^2 = L^2$ and Baumgarte stabilization to avoid the $\theta = 0$ spherical coordinate singularity.
- **Cross-Platform Implementation:** Independent models in **MATLAB**, **Simulink**, and **Simscape Multibody** with three-model validation (`Phase_8_Validation/`).
- **LQR Control & Saturation Analysis:** Full-state 2×8 LQR controller (controllability rank `8/8`) in local relative coordinates $s = [x, y, \xi, \eta, \dot{x}, \dot{y}, \dot{\xi}, \dot{\eta}]^T$ with componentwise force saturation ($\pm 30\text{ N}$ per axis).
- **Interactive 3D Simulator:** Keyboard-controlled real-time MATLAB visualization (`Phase_12_Interactive/interactive_cartpole.m`) requiring only base MATLAB.

---

## System Configuration & Baseline Parameters

| Parameter | Symbol | Baseline Value |
|---|---|---:|
| Cart mass | $M$ | $2.0\text{ kg}$ |
| Pendulum bob mass | $m$ | $0.5\text{ kg}$ |
| Pendulum rod length | $L$ | $1.0\text{ m}$ |
| Gravitational acceleration | $g$ | $9.81\text{ m/s}^2$ |
| Control inputs | $F_x, F_y$ | $\pm 30\text{ N}$ per axis (saturated) |
| Baseline initial inclination | $\theta_0$ | $5^\circ$ |
| Baseline initial azimuth | $\phi_0$ | $30^\circ$ |
| Simulation horizon | $T$ | $15\text{ s}$ |

### LQR Controller Design

To avoid the spherical coordinate singularity at the upright equilibrium, the controller linearizes around the upright configuration using horizontal relative bob coordinates $(\xi, \eta) = (X - x, Y - y)$:

$$Q = \operatorname{diag}(10, 10, 500, 500, 2, 2, 20, 20), \qquad R = \operatorname{diag}(0.5, 0.5)$$

- **Controllability rank:** `8` out of `8`
- **Riccati residual norm:** $\approx 1.92 \times 10^{-10}$
- **Feedback law:** $u = -Ks$, clipped componentwise to $[-30, 30]\text{ N}$

---

## Key Results

### Model Verification & Cross-Platform Validation

- **MATLAB Uncontrolled Verification (15 s):** Maximum rod-length constraint error $\approx 8.59 \times 10^{-11}\text{ m}$; maximum mechanical energy balance error $\approx 3.13 \times 10^{-8}\text{ J}$; inclination diverges from $5^\circ$ to $83.8006^\circ$.
- **Simscape Uncontrolled Energy Conservation:** Maximum energy drift $2.4947 \times 10^{-4}\text{ J}$ ($0.0051\%$ relative) over initial energy $4.8912\text{ J}$.
- **Controlled MATLAB vs. Simulink:** RMS state difference $\approx 2.0094 \times 10^{-7}$ (max $\approx 1.2137 \times 10^{-5}$).
- **Controlled MATLAB vs. Simscape Multibody:** RMS errors of $2.0714 \times 10^{-5}\text{ m}$ (cart position), $1.4410 \times 10^{-5}\text{ m}$ (bob position), $3.2341 \times 10^{-6}\text{ m}$ (relative position), and $5.316 \times 10^{-4}\text{ deg}$ (inclination).

| Three-Model Stabilization | Cart X–Y Trajectory |
|---|---|
| ![Pendulum Stabilization](Phase_8_Validation/Improved_Figures/Phase_8_Pendulum_Stabilization.png) | ![Cart XY Trajectory](Phase_8_Validation/Improved_Figures/Phase_8_Cart_XY_Trajectory.png) |

### Closed-Loop Performance & Stabilization Boundary

- **Baseline ($\theta_0 = 5^\circ, \phi_0 = 30^\circ$):** Settles to $\approx 0.000033^\circ$ with max cart displacement $0.2626\text{ m}$, max $|F_x| = 7.503\text{ N}$, and max $|F_y| = 4.332\text{ N}$.
- **Empirical Stabilization Boundary (15 s, $\pm 30\text{ N}$ limit):** Under the settling criteria (final-second max $\theta < 0.01^\circ$, max angular speed $< 0.001\text{ rad/s}$, final cart speed $< 0.01\text{ m/s}$), the largest verified stabilizable initial inclination is **$46.6^\circ$**, while **$46.7^\circ$** fails to settle.
- **Uncontrolled Sensitivity & Surrogate Modelling:** 81-case combined parameter study ($M, m, L, F_x$) with $\eta^2$ sensitivity ranking and second-order regression validated via leave-one-out cross-validation ($\text{LOOCV } R^2 = 0.9875$ for max cart displacement, $0.9675$ for max cart speed, $0.6572$ for max inclination).

---

## Repository Structure

| Directory | Contents |
|---|---|
| [`Phase_1_System_Definition/`](Phase_1_System_Definition/) | Physical system description, coordinate definitions, assumptions |
| [`Phase_2_Mathematical_Model/`](Phase_2_Mathematical_Model/) | Lagrangian derivation, mass matrix, coordinate singularity notes |
| [`Phase_3_Verification/`](Phase_3_Verification/) | Symbolic verification of equations of motion |
| [`Phase_4_MATLAB_Simulation/`](Phase_4_MATLAB_Simulation/) | Angular & constrained Cartesian ODE solvers (uncontrolled & controlled) |
| [`Phase_5_Animation/`](Phase_5_Animation/) | 3D MATLAB animation scripts |
| [`Phase_6_Simulink/`](Phase_6_Simulink/) | Simulink LQR closed-loop model (`inverted_spherical_pendulum_lqr.slx`) |
| [`Phase_7_Simscape/`](Phase_7_Simscape/) | Simscape Multibody models (`sm_inverted_spherical_pendulum*.slx`) & validation scripts |
| [`Phase_8_Validation/`](Phase_8_Validation/) | Three-model comparison (MATLAB vs. Simulink vs. Simscape) & upright equilibrium tests |
| [`Phase_9_Analysis/`](Phase_9_Analysis/) | Open-loop sensitivity, rotational symmetry, energy drift, 81-case regression & LOOCV |
| [`Phase_10_Control/`](Phase_10_Control/) | LQR gain synthesis, robustness sweeps, actuator saturation & stabilization boundary |
| [`Phase_11_Integration/`](Phase_11_Integration/) | Project file inventory & master result consolidation checks |
| [`Phase_12_Interactive/`](Phase_12_Interactive/) | Real-time keyboard-controlled 3D simulator (`interactive_cartpole.m`) |
| [`Professor_Review/`](Professor_Review/) | Curated review package and master walkthrough (`Professor_Review_Master_Demo.m`) |
| [`Final_Report/`](Final_Report/) | Complete technical research report ([`report.md`](Final_Report/report.md)) & figures |
| [`Documentation/`](Documentation/) | Project log and validation summaries |
| [`Results/`](Results/) & [`Data/`](Data/) | Saved `.mat` simulation data, `.csv` tables, and plots |
| [`Scripts/`](Scripts/) | Plotting, animation, and consolidation utilities |

> **Note:** Large `.avi` video renders (>100 MB) are excluded from version control via `.gitignore` (`*.avi`) and can be regenerated from the saved `.mat` results using [`Professor_Review/10_Comparison_Results/animate_uncontrolled_vs_controlled.m`](Professor_Review/10_Comparison_Results/animate_uncontrolled_vs_controlled.m) or [`Phase_5_Animation/animate_comparison.m`](Phase_5_Animation/animate_comparison.m).

---

## Quick Start

### 1. Interactive 3D Simulator (Base MATLAB only)

Run the standalone interactive cart-pole simulator from the repository root:

```matlab
addpath('Phase_12_Interactive');
interactive_cartpole
```

**Controls:**
- **Arrow keys:** Move cart target position (LQR on) or push cart with $12\text{ N}$ (LQR off)
- **`Shift` + Arrow keys:** Impulse kick on the pendulum bob ($0.7\text{ m/s}$)
- **`W` `A` `S` `D`:** Apply $0.5\text{ N}$ disturbance force directly to the bob
- **`G`:** Toggle random wind gusts
- **`C`:** Toggle LQR controller on/off
- **`F`:** Toggle $\pm 30\text{ N}$ actuator force saturation
- **`1`–`5`:** Reset with initial tilt presets ($5^\circ, 15^\circ, 25^\circ, 35^\circ, 46.6^\circ$)
- **`V` / `Space` / `R` / `Q`:** Slow motion ($0.25\times$), pause, reset, quit

### 2. Core MATLAB Simulations & LQR Design

```matlab
% Uncontrolled Cartesian simulation
run('Phase_4_MATLAB_Simulation/main_cartesian_simulation.m')

% LQR gain design (requires Control System Toolbox)
run('Phase_10_Control/control_design.m')

% Controlled closed-loop simulation
run('Phase_4_MATLAB_Simulation/main_controlled_simulation.m')
```

### 3. Simulink, Simscape & Review Walkthrough

- **Simulink closed-loop model:** open `Phase_6_Simulink/inverted_spherical_pendulum_lqr.slx`
- **Simscape Multibody models:** open `Phase_7_Simscape/sm_inverted_spherical_pendulum.slx` (uncontrolled) or `Phase_7_Simscape/sm_inverted_spherical_pendulum_lqr.slx` (controlled)
- **Guided review demo:** update `projectRoot` in `Professor_Review/Professor_Review_Master_Demo.m` and run it to step through all saved models, plots, and animations

---

## Requirements

- **MATLAB** (core simulations and `interactive_cartpole.m` run with base MATLAB)
- **Symbolic Math Toolbox** (`Phase_3_Verification`)
- **Control System Toolbox** (`lqr` in `Phase_10_Control/control_design.m`)
- **Simulink & Simscape Multibody** (`Phase_6_Simulink`, `Phase_7_Simscape`, `Phase_8_Validation`)
- **Statistics and Machine Learning Toolbox** (regression / analysis scripts in `Phase_9_Analysis`, if re-running from scratch)

---

## Documentation & Scope

For complete derivations, equations, tables, and methodology, see [`Final_Report/report.md`](Final_Report/report.md) and [`Professor_Review/README.md`](Professor_Review/README.md).

All validation in this repository is simulation- and model-based (ideal rigid bodies, massless rod, point-mass bob, frictionless joints, and unconstrained cart rail travel); physical hardware testing is outside the current scope.

