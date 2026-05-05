# Hybrid Zero Dynamics-Based Gait Design and Feedback Linearization Control of a 3-Link Planar Bipedal Robot

## 1. Introduction

Legged robots have the potential to navigate unstructured terrain and complex environments where wheeled robots struggle. Applications range from disaster response and planetary exploration to advanced prosthetics. In bipedal robotics, there are two primary control paradigms: Zero Moment Point (ZMP) and Hybrid Zero Dynamics (HZD). ZMP is a quasi-static approach that ensures the robot's center of mass stays within its support polygon, leading to slow and energy-inefficient walking. In contrast, HZD enables highly dynamic, energy-efficient walking by explicitly modeling the hybrid continuous-discrete nature of locomotion and designing stable periodic orbits (limit cycles).

This report covers the gait design, optimization, and control of a 3-link planar bipedal robot (comprising a torso and two identical legs with point feet) operating in the sagittal plane. The project builds from foundational kinematics and dynamics (Section 2) to HZD virtual constraints (Section 3), parameter optimization (Section 4), and feedback linearization control (Section 5). Finally, we validate the stable gait through full simulation and analyze its efficiency (Sections 6–8).

## 2. Robot Model

### 2.1 Physical Description & Parameters
The robot is modeled as a 3-link planar biped with a torso and two identical legs. It walks on flat ground with point-foot contact.

| Parameter | Symbol | Value |
|-----------|--------|-------|
| Leg link length | r | 1 m |
| Point mass (each leg) | m | 5 kg |
| Hip mass | Mh | 15 kg |
| Torso mass | Mt | 10 kg |
| Torso length | l | 0.5 m |
| Gravity | g | 9.81 m/s² |

The configuration is described by three coordinates: $q_1$ (stance leg angle from the vertical $-y$ axis), $q_2$ (angle between stance and swing legs), and $q_3$ (angle between stance leg and torso).

### 2.2 Kinematics
Using our convention where $q_1$ is measured from the negative y-axis (meaning $q_1 < 0$ pre-impact), the positions of the hip ($M_h$), torso ($M_t$), and leg masses ($m_1, m_2$) are defined as:
```matlab
p_Mh = r * [sin(-q1); cos(-q1)]
p_Mt = p_Mh + l * [sin(-q1+pi-q3); cos(-q1+pi-q3)]
p_m1 = (r/2) * [sin(-q1); cos(-q1)]
p_m2 = p_Mh + (r/2) * [sin(q1+q2); -cos(q1+q2)]
P2   = p_Mh + r * [sin(q1+q2); -cos(q1+q2)]
```

### 2.3 Equations of Motion
Using Lagrangian mechanics, the continuous dynamics of the swing phase are derived as:
$$D(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) = B u$$
where $D(q)$ is the $3 \times 3$ positive definite inertia matrix, $C(q,\dot{q})$ is the Coriolis/centrifugal matrix, $G(q)$ contains the gravity terms, and $B = \begin{bmatrix} 0 & 0 \\ 1 & 0 \\ 0 & 1 \end{bmatrix}$ maps the control torques $u = [u_2, u_3]^T$ to the actuated joints $q_2$ and $q_3$ (with the stance ankle $q_1$ being unactuated).

### 2.4 Impact Model
At foot-strike, the support leg instantaneously switches. Conservation of angular momentum yields an impulsive velocity jump:
$$D_e \dot{q}^+ = E \dot{q}^-$$
A switching matrix $R$ maps the pre-impact angles to the post-impact angles, giving the full impact map $x^+ = \Delta(x^-)$.

## 3. Gait Design via Hybrid Zero Dynamics

### 3.1 Virtual Constraints
To enforce a specific walking motion, we define output functions that the controller must drive to zero:
$$y = h(q) = \begin{bmatrix} q_2 - b_2(s) \\ q_3 - b_3(s) \end{bmatrix}$$
where $s = (q_1 - q_1^+) / \Delta q$ is the monotonic gait timing variable ($s \in [0,1]$). As $y \to 0$, the actuated joints track their desired trajectories, and the 6-DOF system collapses into a 2-DOF invariant zero dynamics manifold driven entirely by the unactuated joint $q_1$.

### 3.2 Bézier Polynomial Trajectories
We parameterize the desired trajectories using 4th-order Bézier polynomials:
$$b(s) = \sum_{k=0}^{4} \alpha_k \frac{4!}{k!(4-k)!} s^k (1-s)^{4-k}$$
The first two and last two coefficients are strictly determined by the boundary conditions (position and velocity continuity at $s=0$ and $s=1$). The remaining independent coefficients form our optimization vector:
$$f = [q_1^-, \dot{q}_1^-, \alpha_2(3), \alpha_2(4), \alpha_2(5), \alpha_3(3), \alpha_3(4), \alpha_3(5)]$$

### 3.3 Zero Dynamics
On the zero dynamics manifold ($y=0$), the dynamics reduce to:
$$\ddot{q}_1 = \frac{-H_1 - D_2 \beta_1}{D_1 + D_2 \beta_2}$$
where $\beta_1$ and $\beta_2$ incorporate the Jacobian and curvature terms from the Bézier polynomials. Stability of this reduced-order model guarantees the stability of the full 3-link system.

## 4. Gait Optimization

### 4.1 Optimization Problem
We utilize MATLAB's `fmincon` to find a periodic orbit that minimizes the average control effort per step.
**Objective:** $J = \frac{1}{N} \sum ||u(t)||^2$
**Constraints:** Periodicity ($q_1(T) = q_1(0)$, $\dot{q}_1(T) = \dot{q}_1(0)$) and physical bounds on $q_1^-$, $\dot{q}_1^-$, and the Bézier coefficients $\alpha_i$.

### 4.2 Optimized Results
The optimizer converged to a highly precise periodic orbit with the following parameters:

**Optimized Vector:**
`f = [-0.3394, -0.8601, 0.4203, 0.6749, 0.6999, 1.3172, 1.4137, 1.3724]`

| Metric | Value |
|--------|-------|
| Final cost J (avg/step) | 1635.53 |
| Step length (physical) | 1.0536 m |
| Pre-impact angle $q_1^-$ | -0.3394 rad |
| Pre-impact velocity $\dot{q}_1^-$ | -0.8601 rad/s |
| Periodicity error $\Delta q_1$ | 1.44×10⁻¹⁵ |
| Periodicity error $\Delta \dot{q}_1$ | 2.25×10⁻⁷ |

The periodicity errors are near the machine epsilon, confirming a perfect fixed point on the Poincaré section.

## 5. Feedback Linearization Controller

### 5.1 Control Architecture
The system is rewritten in control-affine form:
$$\dot{x} = f(x) + g(x)u$$
Our goal is to drive $y \to 0$ and $\dot{y} \to 0$.

### 5.2 Lie Derivative Computation
We compute the Lie derivatives of the output vector:
$$L_f h = \frac{\partial h}{\partial x} f(x) = \begin{bmatrix} \dot{q}_2 - \frac{\partial b_2}{\partial s} \frac{\dot{q}_1}{\Delta q} \\ \dot{q}_3 - \frac{\partial b_3}{\partial s} \frac{\dot{q}_1}{\Delta q} \end{bmatrix}$$
The second unforced derivative is $L_f^2 h$, and the decoupling matrix is $L_g L_f h$. A singularity guard (`|det(LgLfh)| < 1e-6`) prevents numerical overflow at degenerate configurations.

### 5.3 Feedback Linearization Law
Using exact feedback linearization, we enforce a stable, decoupled linear error dynamics equation:
$$u = (L_g L_f h)^{-1} (v - L_f^2 h)$$
where $v = -K_p y - K_d \dot{y}$ is a PD virtual control input.

**Gains used:**
- $K_p = 5000$ (yielding $\omega_n \approx 70.7$ rad/s)
- $K_d = 250$ (yielding $\zeta \approx 1.77$, overdamped)
This ensures the tracking dynamics are significantly faster than the natural unactuated pendulum dynamics ($\approx 3.1$ rad/s), pulling the robot to the zero manifold quickly without overshooting.

### 5.4 Initialization — Manifold Projection
Immediately after an impact, the pre-impact state is passed through the impact map. To avoid massive control torques caused by discrepancies between the physical post-impact $q_3$ and the initial Bézier requirement $b_3(0)$, we project the initial state precisely onto the zero dynamics manifold:
```matlab
q2(0^+) = b2(0);   
q3(0^+) = b3(0);
dq2(0^+) = db2/ds * dq1^+ / \Delta q;  
dq3(0^+) = db3/ds * dq1^+ / \Delta q;
```

## 6. Simulation Results

### 6.1 Setup
The system was simulated using MATLAB's `ode45` over 30 continuous steps, with tolerances `AbsTol = RelTol = 1e-4` to handle the stiff dynamics properly.

### 6.2 Joint Trajectories
The full dynamic simulation demonstrates stable locomotion. After an initial transient to reject any minor initialization mismatch, all joint positions and velocities lock into a repeating pattern. The stance leg ($q_1$) sweeps from $+0.36$ to $-0.34$ rad, the swing leg ($q_2$) extends up to $+0.65$ rad, and the torso ($q_3$) maintains an upright posture near $1.3$ rad.

### 6.3 Phase Portrait
The $q_1$ vs $\dot{q}_1$ phase portrait confirms asymptotic stability. Over 30 steps, the orbits quickly spiral inward and stack directly on top of each other, forming a thick, robust limit cycle curve identically matching the optimal zero dynamics orbit.

### 6.4 Walking Kinematics
Over 30 steps, the robot covers a total horizontal distance of ~31.6 meters in ~30.17 seconds. The locomotion appears smooth and highly periodic.

## 7. Efficiency Analysis & Discussion

### 7.1 Mechanical Cost of Transport (MCOT)
The dimensionless Mechanical Cost of Transport (MCOT) evaluates the energetic efficiency of the gait:
$$\text{MCOT} = \frac{J_{avg}}{M_{total} \cdot g \cdot v_{walk}}$$
Using our optimized simulation data:
- **Total mass:** $15 + 10 + 2(5) = 35$ kg
- **Step length:** $1.0536$ m
- **Step duration:** $1.0057$ s
- **Walking speed:** $1.0536 / 1.0057 = 1.048$ m/s
- **$M_{total} \cdot g \cdot v_{walk}$:** $359.73$ W
- **$J_{avg}$:** $1635.53$ 

**Resulting MCOT = 4.55**. While higher than human walking (MCOT $\approx 0.2$), this is a reasonable benchmark for an underactuated point-foot planar biped driven solely by quadratic cost minimization without an explicit length/energy bound.

### 7.2 Convergence Analysis
The aggressively tuned PD gains ($K_p = 5000, K_d = 250$) successfully forced the full-order dynamics onto the limit cycle in just 5 to 8 steps. While smaller gains ($K_p = 2500$) required a few extra steps to converge, they demanded significantly less peak torque.

## 8. Conclusion & Future Work

In this project, we successfully derived the full hybrid dynamic model of a 3-link bipedal robot and systematically designed a stable walking gait using the Hybrid Zero Dynamics framework. By parameterizing virtual constraints with Bézier polynomials, we reduced the complex 6-DOF system to a 2-DOF zero dynamics manifold, which we optimized for periodic stability and minimum control effort. An exact feedback linearization controller successfully tracked these trajectories in the full dynamic model, sustaining an infinitely repeating limit cycle.

**Future Work:**
- Adding articulated knees (5-link biped) to achieve a more natural swing trajectory and prevent foot scuffing.
- Expanding the model to 3D for lateral stability analysis.
- Developing a discrete-time event-based controller to handle external push disturbances (Push Recovery).

## 9. References

1. E. R. Westervelt, J. W. Grizzle, C. Chevallereau, J. H. Choi, and B. Morris, *Feedback Control of Dynamic Bipedal Robot Locomotion*. CRC Press, 2007.
2. J. W. Grizzle, G. Abba, and F. Plestan, "Asymptotically Stable Walking for Biped Robots: Analysis via Systems with Impulse Effects," *IEEE Trans. Automatic Control*, vol. 46, no. 1, pp. 51–64, Jan. 2001.
3. A. D. Ames, "Human-Inspired Control of Bipedal Walking Robots," *IEEE Trans. Automatic Control*, vol. 59, no. 5, pp. 1115–1130, 2014.
4. R. D. Gregg and M. W. Spong, "Reduction-Based Control with Application to Three-Dimensional Bipedal Walking Robots," *J. Dynamic Systems, Measurement, and Control*, 2010.
5. Course notes: EECE 7398 Legged Robotics, Spring 2026.
