# SCARA Robot Pick-and-Place 4-DOF (PRRR) 

Design, modeling, control, and simulation of a low-cost **4-DOF SCARA manipulator arm (PRRR architecture)** dedicated to *pick-and-place* operations of lightweight parts (up to 500 g in simulation), with a potential physical prototype planned soon.

The project follows a progressive engineering approach: full validation under **MATLAB / Simulink / Simscape Multibody**, with a software architecture designed to interface afterward with a low-cost physical prototype driven by **a microcontroller** (NEMA 17, 28BYJ-48 stepper motors and MG90S gripper).

---

**Kinematic structure:** PRRR with a vertical prismatic Z axis at the base (d), shoulder (θ2), elbow (θ3) and wrist (θ4), with links l ≈ 150 mm and 2 ≈ 150 mm (workspace R ≈ 300 mm, Z ≈ 100 mm).
- **Modeling & Control:**
  - Analytical forward and inverse geometric models (elbow-right / elbow-left configurations).
  - Point-to-point trajectory generation (polynomial / trapezoidal profiles) and Cartesian interpolations.
  - Analytical 2R planar dynamic model and multibody model under **Simscape Multibody**.
  - Joint **PID** control and advanced **computed torque** law (in simulation), supervised by a state machine (**Stateflow**) and safety functions (emergency stop, software limits).

## Repository Structure
**Kinematics and trajectory**   /Parameters, forward/inverse kinematics (FK/IK) and trajectories.

**Inertia and PID** /Inertia model, PID synthesis and single-joint step tests.

**Simscape tests** /Building and validating the Simscape Multibody model.

**README.md**
 
**journal.md**


## Target Validation Criteria (Simulation)

| Criterion | Target in simulation |
| :--- | :---: |
| **Static position error** | ≤ 0,5 mm |
| **Trajectory tracking error (RMS)** | ≤ 1 mm |
| **Repeatability** | ≤ ±0,3 mm |
| **Cycle time (pick-and-place)** | ≤ 6 s |
| **Payload** | 500 g |
| **Workspace** | R ≈ 300 mm, Z ≈ 100 mm |

---
