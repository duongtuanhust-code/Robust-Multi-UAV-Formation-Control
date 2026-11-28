
# Robust Multi-UAV Formation Control

![MATLAB](https://img.shields.io/badge/MATLAB-R2025a-orange)
![Simulink](https://img.shields.io/badge/Simulink-Simulation-blue)
![Control](https://img.shields.io/badge/Control-Nonlinear-green)
![Research](https://img.shields.io/badge/Research-Autonomous%20Systems-purple)

## 1. Project Overview

This project investigates robust multi-UAV formation control using PI-Backstepping and Higher-Order Sliding Mode (HOSM) disturbance observation within a leader-follower formation framework.

The research focuses on nonlinear dynamic modeling, cooperative control, trajectory tracking, formation maintenance, and disturbance rejection.

The simulation framework is implemented in MATLAB/Simulink R2025a.

## 2. Research Objectives

- Nonlinear dynamic modeling of multiple UAVs.
- PI-Backstepping controller implementation.
- HOSM disturbance observer implementation.
- Leader-follower formation coordination.
- Trajectory tracking and formation maintenance.
- Comparative performance evaluation with and without HOSM.

## 3. Control Methodology

| Component | Method |
|---|---|
| System modeling | Nonlinear UAV dynamics |
| Controller | PI-Backstepping |
| Disturbance observer | Higher-Order Sliding Mode (HOSM) |
| Formation strategy | Leader-Follower |
| Simulation environment | MATLAB/Simulink R2025a |

## 4. Simulation Results

### HOSM ON/OFF Performance Comparison

![HOSM Comparison](figure/Compare_HOSM_ON_OFF_white.png)

Comparative simulation results between PI-Backstepping control with and without HOSM disturbance compensation.

### Simulation Demonstrations

#### Without HOSM — Baseline Controller

Formation tracking using PI-Backstepping control.

https://github.com/user-attachments/assets/bfe13c4c-ef07-4868-9131-7dbff209685f

#### With HOSM — Robust Controller

Formation tracking using PI-Backstepping
with a HOSM disturbance observer.

https://github.com/user-attachments/assets/4efeaee4-5c13-4834-9eca-86aa87a1e0e3

## 5. Repository Structure

| Directory | Description |
|---|---|
| simulation/ | MATLAB scripts and Simulink models |
| simulation/source/ | Supporting source code |
| simulation/results/ | Simulation results and MATLAB figures |
| figure/ | Performance comparison images |
| videos/ | UAV formation simulation videos |
| BANG_TIN_HIEU_VI.md | Technical signal documentation |

## 6. Main Simulation Files

| File | Description |
|---|---|
| UAV_Formation_MF_R2025a.slx | Main Simulink model |
| THAM_SO_UAV.m | UAV and controller parameters |
| RUN_COMPARE_HOSM.m | Comparative simulation |
| PLOT_COMPARE_HOSM.m | HOSM ON/OFF comparison |
| PLOT_UAV.m | UAV formation visualization |
| EVALUATE_UAV_METRICS.m | Performance evaluation |
| EVALUATE_UAV_METRICS_CORE.m | Metric calculation functions |

## 7. Software Requirements

- MATLAB R2025a
- Simulink
- Additional toolboxes required by the simulation model

## 8. Research Scope

This project is a numerical implementation and investigation of published nonlinear formation control methods.

The research includes controller implementation, simulation integration, comparative performance evaluation, and result visualization.

## 9. Future Development

- Robustness analysis under parameter uncertainties
- Formation reconfiguration
- Collision avoidance
- Distributed cooperative control
- Real-time simulation
- Hardware-in-the-loop validation

## 10. References

Original research references and detailed implementation notes will be provided.

## 11. Author

**Duong Quoc Tuan**

Research Interests:

- Nonlinear Control Systems
- Autonomous Systems
- UAV Guidance and Control
- Multi-Agent Systems
- Robotics
- Dynamic Modeling and Simulation

---

Developed for academic research and engineering simulation.
