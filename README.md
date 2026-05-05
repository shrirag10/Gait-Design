<p align="center">
  <img src="figures/walking_snapshots.png" alt="Walking Simulation Snapshots" width="100%"/>
</p>

<h1 align="center">🦿 Hybrid Zero Dynamics Gait Design</h1>
<h3 align="center">Feedback Linearization Control of a 3-Link Planar Bipedal Robot</h3>

<p align="center">
  <em>EECE 7398 — Legged Robotics Final Project · Northeastern University · Spring 2026</em>
</p>

<p align="center">
  <a href="#overview">Overview</a> •
  <a href="#results">Results</a> •
  <a href="#getting-started">Getting Started</a> •
  <a href="#project-structure">Project Structure</a> •
  <a href="#methodology">Methodology</a> •
  <a href="#references">References</a>
</p>

---

## Overview

This repository implements a complete **Hybrid Zero Dynamics (HZD)** pipeline for designing and controlling stable walking gaits on a 3-link planar bipedal robot. The project spans from first-principles Lagrangian modeling through gait optimization to closed-loop simulation with exact feedback linearization.

**Key highlights:**
- 🔧 **Full symbolic derivation** of the robot's dynamics (inertia, Coriolis, gravity matrices) and impact map via MATLAB's Symbolic Toolbox
- 📐 **Virtual constraint design** using 4th-order Bézier polynomials parameterized by a monotonic gait timing variable
- ⚡ **Constrained nonlinear optimization** (`fmincon`) achieving machine-precision periodicity (|Δq₁| ~ 10⁻¹⁵)
- 🎯 **Exact output feedback linearization** with online Lie derivative and decoupling matrix computation
- ✅ **30-step full-dynamics simulation** confirming asymptotic convergence to a stable limit cycle

| Metric | Value |
|--------|-------|
| Walking speed | **1.048 m/s** |
| Step length | **1.054 m** |
| MCOT (Mech. Cost of Transport) | **4.55** |
| Periodicity error (position) | **1.44 × 10⁻¹⁵** |
| Convergence | **5–8 steps** |

---

## Results

### Phase Portrait — Full Dynamics (30 steps)
<p align="center">
  <img src="figures/phase_portrait.png" alt="Phase Portrait" width="55%"/>
</p>

All 30 orbits superimpose into a single indistinguishable curve, confirming that the feedback linearization controller holds the system exactly on the limit cycle designed by the HZD optimizer.

### Joint Trajectories
<p align="center">
  <img src="figures/joint_trajectories.png" alt="Joint Trajectories" width="70%"/>
</p>

Joint angles (top) and velocities (bottom) for all three links over 30 steps. After a brief transient, all trajectories lock into a perfectly repeating periodic pattern.

### Zero Dynamics Phase Portrait (5 steps)
<p align="center">
  <img src="figures/zd_phase_portrait_5step.png" alt="Zero Dynamics Phase Portrait" width="55%"/>
</p>

Starting from the initial pre-impact condition (×), the zero dynamics orbit converges rapidly onto a closed limit cycle, confirming the optimizer found a genuine periodic orbit.

---

## Robot Model

<p align="center">
  <img src="EECE7398_project_unfinished/EECE7398_project_unfinished/fig-1.png" alt="Robot Model" width="30%"/>
</p>

A 3-link planar biped in the sagittal plane with **point feet** (no ankle actuation):

| Parameter | Symbol | Value |
|-----------|--------|-------|
| Leg link length | r | 1 m |
| Point mass (each leg) | m | 5 kg |
| Hip mass | Mₕ | 15 kg |
| Torso mass | Mₜ | 10 kg |
| Torso length | l | 0.5 m |
| Total mass | M_total | 35 kg |
| Gravity | g | 9.81 m/s² |

**Generalized coordinates:**
- `q₁` — Stance leg angle (absolute, from −y axis; **unactuated**)
- `q₂` — Inter-leg angle (swing leg relative to stance leg; **actuated**)
- `q₃` — Torso angle (relative to stance leg; **actuated**)

The system has **1 degree of underactuation** — the stance ankle is passive, making the robot a driven inverted pendulum.

---

## Getting Started

### Prerequisites
- **MATLAB R2020b+** with the Symbolic Math Toolbox
- No external libraries or toolboxes required

### Quick Start

```bash
# Clone the repository
git clone https://github.com/<your-username>/Gait-Design.git
cd Gait-Design
```

Open MATLAB and navigate to `EECE7398_project_unfinished/EECE7398_project_unfinished/`.

#### 1. Generate symbolic functions (one-time setup)
```matlab
>> genrate_functions
```
This symbolically derives D, C, G, B matrices, the impact map, Lie derivative terms, and zero dynamics vectors, writing them as auto-generated `.m` files to the `autogen/` directory.

#### 2. Run the gait optimizer
```matlab
>> Optimize
```
Uses `fmincon` (interior-point) to find the optimal periodic orbit. The optimizer output is the parameter vector `f` containing pre-impact states and free Bézier coefficients.

#### 3. Simulate zero dynamics (reduced-order validation)
```matlab
>> sim_and_plot_ZD
```
Runs 5 steps of the 2-DOF zero dynamics to verify the limit cycle before full simulation.

#### 4. Run the full-dynamics simulation
```matlab
>> sim_and_plot_full_dynamics
```
Simulates 30 steps of the full 6-state hybrid system with feedback linearization control. Generates joint trajectory plots and a real-time walking animation.

#### 5. Export all publication figures
```matlab
>> export_figures
```
Generates all figures (phase portraits, joint trajectories, walking snapshots) and saves them to `figures/`.

---

## Project Structure

```
Gait-Design/
├── README.md                           # This file
├── Final_Project_Report.pdf            # Full IEEE-format technical report
├── Final_Project_Report.tex            # LaTeX source
├── figures/                            # Generated simulation figures
│   ├── joint_trajectories.png
│   ├── phase_portrait.png
│   ├── walking_snapshots.png
│   ├── zd_phase_portrait.png
│   └── zd_phase_portrait_5step.png
├── gen_figs2.py                        # Python script for synthetic figures
│
└── EECE7398_project_unfinished/
    └── EECE7398_project_unfinished/    # Main MATLAB codebase
        │
        ├── genrate_functions.m         # [STEP 1] Symbolic derivation of all dynamics
        ├── Optimize.m                  # [STEP 2] Gait optimization via fmincon
        ├── sim_and_plot_ZD.m           # [STEP 3] Zero dynamics simulation & plots
        ├── sim_and_plot_full_dynamics.m# [STEP 4] Full dynamics sim (30 steps)
        ├── export_figures.m            # [STEP 5] Export all publication figures
        │
        ├── func_full_dynamics.m        # ODE for full 6-state swing dynamics
        ├── func_feedback.m             # Feedback linearization controller
        ├── func_zero_dynamics.m        # ODE for 2-state zero dynamics
        ├── func_impact_map.m           # Instantaneous impact map (Δ)
        ├── func_compute_control_action.m # Post-compute u on ZD manifold
        ├── sim_zero_dynamics.m         # Single-step ZD simulator
        ├── animate_results.m           # Real-time walking animation
        ├── plot_trajectories.m         # Joint trajectory plotting
        ├── set_path.m                  # Path setup for util/ and autogen/
        │
        ├── autogen/                    # Auto-generated symbolic functions
        │   ├── func_compute_D_C_G_B.m          # Inertia, Coriolis, Gravity, B matrices
        │   ├── func_compute_De_E_dY_dq.m       # Extended inertia & impact Jacobian
        │   ├── func_compute_beta1.m            # Bézier curvature term (β₁)
        │   ├── func_compute_dLfh.m             # Jacobian of Lie derivative (for FB lin.)
        │   ├── func_compute_eta2.m             # Zero dynamics energy term
        │   └── func_compute_pMh_pMt_pm1_pm2_pcm_P2.m  # Forward kinematics
        │
        └── util/                       # Utility functions
            ├── bezier.m                # Bézier polynomial evaluation
            ├── d_ds_bezier.m           # Bézier first derivative (db/ds)
            ├── func_gait_timing.m      # Gait timing variable σ(q₁)
            ├── func_map_z_x.m          # Map ZD states → full states
            ├── func_model_params.m     # Robot physical parameters
            └── write_symbolic_term_to_mfile.m  # Symbolic-to-code writer
```

---

## Methodology

### 1. Hybrid Dynamic Model

The walking cycle is modeled as a **hybrid dynamical system** with two modes:

**Continuous swing phase** (Lagrangian mechanics):

$$D(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) = Bu$$

**Discrete impact event** (conservation of angular momentum):

$$x^+ = \Delta(x^-)$$

At foot-strike, a switching matrix `R` relabels the legs, and the extended inertia matrix `Dₑ` computes the velocity jump from impulsive ground forces.

### 2. Virtual Constraints & Zero Dynamics

Two output functions constrain the actuated joints to follow Bézier polynomial references:

$$y = h(q) = \begin{bmatrix} q_2 - b_2(\sigma) \\ q_3 - b_3(\sigma) \end{bmatrix}$$

where σ = (q₁ − q₁⁺)/Δq ∈ [0,1] is the monotonic gait timing variable. When y = 0, the 6-DOF system collapses to a **2-DOF zero dynamics manifold** governed solely by the unactuated stance leg:

$$\ddot{q}_1 = \frac{-H_1 - D_2 \beta_1}{D_1 + D_2 \beta_2}$$

### 3. Gait Optimization

The optimizer searches for a periodic orbit that minimizes average quadratic torque:

- **Objective:** J = (1/N) Σ‖u(t)‖²
- **Equality constraints:** Poincaré fixed point — the state returns to itself after one step + impact
- **Box constraints:** Physical bounds on pre-impact angle and velocity
- **Solver:** MATLAB `fmincon` (interior-point, 200 function evaluations)

### 4. Feedback Linearization Controller

An exact input-output linearization controller drives the system onto the zero dynamics manifold:

$$u = (L_g L_f h)^{-1} (v - L_f^2 h)$$

where `v = −Kp·y − Kd·ẏ` is a PD virtual control with:
- **Kp = 5000** → ωₙ ≈ 70.7 rad/s
- **Kd = 250** → ζ ≈ 1.77 (overdamped)

The tracking bandwidth is ~23× the natural pendulum frequency, ensuring fast convergence without overshoot. A singularity guard (|det(LgLfh)| < 10⁻⁶) prevents numerical overflow at degenerate configurations.

### 5. Manifold Projection

After each impact, the post-impact state is **projected onto the zero dynamics manifold** at σ = 0 to eliminate initial tracking error and avoid large transient torques:

```matlab
q2(0⁺) = b2(0);    q3(0⁺) = b3(0);
dq2(0⁺) = db2/ds · dq1⁺/Δq;    dq3(0⁺) = db3/ds · dq1⁺/Δq;
```

---

## Efficiency Analysis

| System | MCOT | Speed (m/s) |
|--------|------|-------------|
| Human (level walking) | ~0.05–0.2 | 1.3 |
| Passive dynamic walkers | < 0.2 | 0.5 |
| Powered bipeds (typical) | 0.5–3.0 | varied |
| **This work (3-link HZD)** | **4.55** | **1.048** |

The higher MCOT relative to human walking is expected for a point-foot robot without ankle push-off, elastic energy storage, or positive-work-only cost optimization.

---

## Future Work

- **5-link robot with knees** — Natural swing-leg clearance and more human-like trajectories
- **Powered ankle** — Toe-off push-off (could reduce MCOT by 2–3×)
- **3D extension** — Lateral stability via controlled symmetries
- **Push recovery** — Event-based foot placement for disturbance rejection
- **Model Predictive Control** — Real-time terrain-adaptive gait planning using ZD as prediction model

---

## Authors

| Name | Email |
|------|-------|
| **Shriman Raghav Srinivasan** | srinivasan.shrim@northeastern.edu |
| **Gautham Ramkumar** | ramkumar.g@northeastern.edu |
| **Prasath Saravanan** | saravanan.pras@northeastern.edu |
| **Garett Christopher** | christopher.g@northeastern.edu |

---

## References

1. E. R. Westervelt, J. W. Grizzle, C. Chevallereau, J. H. Choi, and B. Morris, *Feedback Control of Dynamic Bipedal Robot Locomotion*. CRC Press, 2007.
2. J. W. Grizzle, G. Abba, and F. Plestan, "Asymptotically Stable Walking for Biped Robots: Analysis via Systems with Impulse Effects," *IEEE Trans. Automatic Control*, vol. 46, no. 1, pp. 51–64, Jan. 2001.
3. A. D. Ames, "Human-Inspired Control of Bipedal Walking Robots," *IEEE Trans. Automatic Control*, vol. 59, no. 5, pp. 1115–1130, 2014.
4. R. D. Gregg and M. W. Spong, "Reduction-Based Control with Application to Three-Dimensional Bipedal Walking Robots," *J. Dynamic Systems, Measurement, and Control*, 2010.
5. F. Plestan, J. W. Grizzle, E. R. Westervelt, and G. Abba, "Stable Walking of a 7-DOF Biped Robot," *IEEE Trans. Robot. Autom.*, vol. 19, no. 4, pp. 653–668, Aug. 2003.

---

## License

This project was developed as part of EECE 7398 Legged Robotics at Northeastern University. For academic use only.
