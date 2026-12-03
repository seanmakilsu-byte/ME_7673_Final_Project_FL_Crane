
# ME 7673 Final Project - Nonlinear Gantry Crane Control

**Author:** Sean Maki  
**Course:** ME 7673 - Advanced Mechanical System Control  
**University:** Louisiana State University  
**Date:** December 4, 2026

## 1. Project Overview

The objective of this project is to control the payload position of a nonlinear gantry crane while minimizing pendulum swing angles.

This project builds on the gantry crane dynamics developed as part of my research and proposed in my midterm project. Two control techniques are implemented and compared:

- Feedback Linearization (FL)
- Proportional-Derivative Control with a Reference Governor (PD + RG)

The performance of each controller is evaluated through nonlinear MATLAB simulations under nominal conditions, parameter perturbations, and nonzero initial pendulum angles.

## 2. System Model and Stability Analysis

The gantry crane is modeled as a 10-state nonlinear Euler-Lagrange system that accounts for:

- Trolley position and velocity in the X and Y directions.
- Payload swing angles and angular velocities.
- Payload twist angle and angular velocity.
- First-order servo motor dynamics.

The analysis includes:

- Open-loop equilibrium points.
- Open-loop Lyapunov stability analysis of the pendulum dynamics.
- Input-output feedback linearization.
- Closed-loop tracking error stability analysis.
- Theoretical controller gain selection.

The detailed model, mathematical derivations, and stability analysis are provided in the project documentation.



## 3. Project Documentation

The following documents contain the complete technical report and supporting mathematical derivations:

- [Final Project Report](Write%20ups/Maki_Sean_ME_7673_Project_Write_up_report.pdf): Nonlinear model, system parameters, controller design, simulation results, performance comparison, and discussion.

- [Handwritten Notes and Derivations](Write%20ups/handwritten_notes_and_derivations.pdf): Equilibrium points, feedback linearization controller derivation, Lyapunov stability analysis, and controller gain selection.


## 4. Repository Structure

| Folder | Description |
|---|---|
| Nominal Plant | Nominal system with zero initial conditions. |
| Perturbed Plant | System with mass and Coriolis matrices multiplied by 1.5. |
| IC2x2y | Nominal system with initial swing angles of 2 and 2 degrees. |
| IC10x5y | Nominal system with initial swing angles of 10 and 5 degrees. |
| Helper code | MATLAB scripts used for symbolic mathematical derivations. |
| Write ups | Final project report and handwritten derivations. |


## 5. Software Requirements

The simulations were developed and tested using:

- MATLAB R2023b (Update 11)
- MATLAB Version 23.2.0.3097123
- Windows 11 Enterprise

### Required Toolboxes

- No additional MATLAB toolboxes are required for the simulation and plotting scripts.
- Symbolic Math Toolbox is required only for the mathematical derivation scripts located in the `Helper code` folder.

The helper scripts are not required to reproduce the simulation results.


## 6. Reproducing the Simulation Results

### 6.1 Download the Repository

1. Click the green **Code** button on the GitHub repository.
2. Select **Download ZIP**.
3. Extract the downloaded ZIP file.
4. Open MATLAB.
5. Navigate to the extracted repository using the MATLAB Current Folder browser.

### 6.2 Select a Simulation Case

Four simulation cases are provided:

| Folder | Simulation Conditions |
|---|---|
| `Nominal Plant` | Nominal plant dynamics with zero initial conditions. |
| `Perturbed Plant` | Mass and Coriolis matrices multiplied by 1.5. |
| `IC2x2y` | Nominal plant with initial swing angles of 2 degrees in both directions. |
| `IC10x5y` | Nominal plant with initial swing angles of 10 and 5 degrees, respectively. |

Each simulation case should be run independently. Set the MATLAB Current Folder to the desired simulation folder before executing any scripts.

### 6.3 Full Simulation Execution Order

To reproduce the results for a selected simulation case:

1. Run `Test_Crane_Twist_Dyn_Sim_1D_RG.m`.

   This script:
   - Simulates the PD + Reference Governor controller.
   - Uses fourth-order Runge-Kutta (RK4) numerical integration.
   - Generates the Reference Governor simulation figures.
   - Generates or overwrites `Rigid_Payload_Sim_PtoP_RG.csv`.

2. Run `Main_Script.m`.

   This script:
   - Simulates the Feedback Linearization controller using `ode45`.
   - Imports the Reference Governor simulation results from the CSV file.
   - Calculates the payload positions and tracking errors.
   - Calculates the RMS tracking error for both controllers.
   - Generates the comparison figures used in the project report.

3. Repeat this process for each of the four simulation folders.

The two scripts can also be executed sequentially from the MATLAB Command Window:

```matlab
Test_Crane_Twist_Dyn_Sim_1D_RG
Main_Script
```

### 6.4 Quick Reproduction of Results

Previously generated Reference Governor simulation data is included in each simulation folder as `Rigid_Payload_Sim_PtoP_RG.csv`.

To reproduce the comparison figures without rerunning the Reference Governor simulation:

1. Navigate to the desired simulation folder.
2. Run `Main_Script.m`.

The script will simulate the Feedback Linearization controller and use the existing Reference Governor data to generate the comparison figures.

### 6.5 Expected Simulation Results

Each simulation case produces the following comparison figures:

- Payload position versus time.
- Payload tracking error versus time.
- Pendulum swing angles versus time.
- Velocity profiles intended for implementation on the physical crane versus time.

For Feedback Linearization, the velocity profiles are the directly calculated controller commands. For PD + RG, the velocity profiles are the trolley velocities obtained from the Reference Governor simulation.

The RMS tracking errors for both controllers are displayed in the MATLAB Command Window.

The simulation results can be compared with the figures and quantitative results presented in the final project report located in the `Write ups` folder.

### 6.6 Supporting Functions and Helper Code

The following MATLAB functions are called automatically by the simulation scripts and do not need to be executed separately:

- `pend_dyn_FL.m` or the corresponding case-specific FL dynamics function.
- `rigidPayloadMassMatrix.m`
- `rigidPayloadCoriolis.m`

The `Helper code` folder contains symbolic MATLAB scripts used for mathematical derivations and equilibrium calculations.

These scripts require the Symbolic Math Toolbox but are not required to reproduce the numerical simulation results.

## 7. Performance Evaluation

The two controllers are compared using:

- Payload position tracking.
- Payload position tracking error.
- Pendulum swing angles.
- Commanded trolley velocities.
- RMS tracking error.
- Robustness to parameter perturbations.
- Performance under nonzero initial conditions.

The simulation results, figures, quantitative comparisons, and discussion are provided in the final project report.

## 8. Conclusions and Limitations

Feedback linearization and PD with a reference governor provide different advantages and limitations for nonlinear gantry crane control.

The simulations investigate the trade-offs between payload tracking performance, swing suppression, commanded velocity oscillations, and robustness to model uncertainty.

The theoretical closed-loop stability analysis applies to the nominal, unsaturated tracking-error dynamics when the feedback linearization decoupling matrix is invertible. Internal pendulum responses are evaluated through simulation.

## 9. References

References are provided in the final project report.

Additional attribution for externally developed code should be included here where applicable.

## 10. AI Use and Personal Contributions

AI was used to assist in writing LATEX equations, helping with code syntax and conceptual issues to help derive equations.

Handwritten calculations, Reports, and code all originated by myself and was not primarily generated by AI. It was only used as a learning tool, and assistant in time consuming non-important tasks. 
