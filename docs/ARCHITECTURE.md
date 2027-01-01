# GustBreak Technical Architecture & Mathematical Formulation

This document specifies the mathematical models, coordinate conventions, 6-subsystem Simulink architecture (`models/gustbreak_windwall_sil.slx`), 12-state Error-State EKF (`Sensor_Suite_and_EKF`), embedded ISO C11 SIL core (`firmware_c_sil/`), Monte Carlo plant-uncertainty framework, and GenAI Red/Blue Chaos Immunity engine (`genai_redteam/`) built for **MathWorks Global Student Challenge 2026 (Drones Category)**.

---

## 1. Coordinate Frames, Attitude Convention & Minimal Toolbox Footprint

- **World Frame ($\mathcal{W}$, ENU)**: $+X$ downwind (away from wind-wall at $x=-1.2\text{ m}$), $+Y$ crosswind left, $+Z$ up; $\mathbf{g}_W = [0,0,-9.80665]^T\text{ m/s}^2$.
- **Body Frame ($\mathcal{B}$, FLU)**: $+x_B$ forward, $+y_B$ left, $+z_B$ collective thrust axis.
- **Attitude Representation**: Singularity-free Hamilton scalar-first unit quaternion $\mathbf{q}=[q_w,q_x,q_y,q_z]^T\in\mathbb{S}^3$ with continuous Baumgarte norm stabilization ($k_q=20\text{ s}^{-1}$) under fixed-step `ode4` (RK4) at 240 Hz.
- **Zero-Extra-Toolbox Portability**: Runs natively on **base MATLAB + base Simulink (R2026b)** with zero Aerospace Blockset or Control System Toolbox dependencies.

---

## 2. Programmable 8×8 Multi-Fan Wind-Wall Digital Twin (`Programmable_WindWall_DigitalTwin`, 120 Hz)

Rather than testing UAV controllers solely on idealized analytical step functions, GustBreak embeds a **64-fan programmable wind-wall digital twin** (pure open-source synthetic physics based on Caltech GALCIT `fan-club` MkIV topology; zero unpublished lab measurements):

1. **Nonlinear Monotonic PWM-to-Airspeed Curve**:
   $$U_\text{cmd}(d) = U_{\max}\, d^{0.88}\,\bigl(1 - 0.06(1-d)\bigr), \qquad U_{\max} = 12.0\text{ m/s}$$
2. **Per-Fan Asymmetric Electromechanical Lag** ($\tau_\text{up}=0.35\text{ s}$, $\tau_\text{down}=0.65\text{ s}$, deterministic $\pm 2\%$ fan-to-fan spread $\eta_{rc}$):
   $$U_{rc}[k+1] = U_{rc}[k] + \Bigl(1 - e^{-\Delta t / (\eta_{rc}\tau_{rc})}\Bigr)\bigl(U_{\text{cmd},rc}[k] - U_{rc}[k]\bigr)$$
   Explicitly stored in native Simulink `Unit Delay` state registers (`UD_FanVel_Stag_64` and parallel synchronous baseline `UD_FanVel_Sync_64`).
3. **Block-Supercell Temporal Staggering + Overdrive Release + Active Braking**:
   Periodic partitioning (`1x1`, `1x2`, `2x2`, `2x3`, `2x4`) allocates overdriven bursts ($d_\text{boost} = \text{clip}(d_\text{base} + g_\text{ov}\Delta d, 0, 1)$) released at staggered intervals around analytical crossover $t_\text{cross} = -\tau_\text{up}\ln(1 - \Delta d/(d_\text{boost}-d_\text{base}))$, achieving **2.75×–4.00× faster gust-front rise time ($t_{10\to 90}$)** than synchronous stepping while maintaining downstream spatial CV $\approx 3.2\%$.
4. **2D Separable Gaussian Downstream Mixing, Convective Advection Delay & Dryden Turbulence**:
   A 5-tap separable Gaussian kernel ($\sigma=1.35\text{ cells}$) mixes adjacent jets; a native Simulink `Delay` block (`DelayLength = 10`, $83\text{ ms}$) models convective transport; three native `Discrete Filter` blocks implement exact Tustin MIL-F-8785C Dryden turbulence with $1/\sqrt{\Delta t}$ scaling.
5. **Spatial 3D Sampling & Wind-Shear Jacobian**:
   Bilinear interpolation over the 8×8 virtual Pitot grid ($y\in[-1.2,1.2]\text{ m}$, $z\in[0.2,2.2]\text{ m}$), axial decay, lateral/vortex swirl, and central finite-difference spatial Jacobian $J_W = \nabla_{\mathbf{p}}\mathbf{w}_W$ drive rotor H-force, bluff-body drag, CoP torque, and differential span-shear torque.

---

## 3. Realistic Sensor Suite & 120 Hz 12-State Error-State EKF (`Sensor_Suite_and_EKF`)

Switchable via `cfg.use_ekf` (`0` = Ideal Truth, `1` = Realistic Noisy Sensors + 12-State ES-EKF):
- **Realistic Seeded Sensor Model**: Injects UWB/Baro position noise ($\sigma_p = 1.2\text{ cm}$ + optional 100 ms 50 cm NLOS multipath outlier bursts), optical-flow velocity noise ($\sigma_v = 3.0\text{ cm/s}$), MEMS IMU gyro noise ($\sigma_\omega = 0.02\text{ rad/s}$) + persistent gyro bias $[0.014, -0.011, 0.008]^T\text{ rad/s}$, and noisy AHRS orientation jitter ($\sigma_\theta = 0.012\text{ rad} \approx 0.69^\circ$).
- **6-State Translational Kalman Filter + Mahalanobis $\chi^2$ Outlier Gate**:
  Propagates $[\mathbf{p}; \mathbf{v}]\in\mathbb{R}^6$ and $6\times 6$ covariance $\mathbf{P}_{pv}$ (`UD_ekf_P_pv`) under white-noise acceleration process noise ($\sigma_a = 14\text{ m/s}^2$). Each UWB measurement is gated by its Normalized Innovation Squared:
  $$\mathrm{NIS}_p = \mathbf{r}_p^T \mathbf{S}_p^{-1} \mathbf{r}_p \le \chi^2_{3,0.999} = 16.266$$
  Outlier bursts exceeding the $\chi^2$ gate are rejected before updating state, followed by sequential optical-flow velocity fusion using the numerically guaranteed PSD **Joseph-form covariance update**:
  $$\mathbf{P}^+ = (\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}^-(\mathbf{I}-\mathbf{K}\mathbf{H})^T + \mathbf{K}\mathbf{R}\mathbf{K}^T$$
- **6-State Rotational Error-State EKF ($SO(3)$ Quaternion + Gyro-Bias)**:
  Propagates nominal quaternion $\hat{\mathbf{q}} \leftarrow \hat{\mathbf{q}}\otimes\exp((\boldsymbol{\omega}_m - \hat{\mathbf{b}}_g)\Delta t)$ and error-state covariance $\mathbf{P}_a\in\mathbb{R}^{6\times 6}$ (`UD_ekf_P_att`) via the right-invariant Jacobian $\mathbf{F}_a = \begin{bmatrix}\mathbf{I}_3 - [\hat{\boldsymbol{\omega}}\times]\Delta t & -\Delta t\,\mathbf{I}_3 \\ \mathbf{0}_3 & \mathbf{I}_3\end{bmatrix}$, fuses geodesic $SO(3)$ quaternion innovations via Joseph form + reset Jacobian $\mathbf{G}=\text{blkdiag}(\mathbf{I}_3 - \frac{1}{2}[\delta\boldsymbol{\theta}\times], \mathbf{I}_3)$, and exports real-time $3\sigma$ bounds (`ekf_diag_log`).
- **Verified Estimation Performance**: Achieves **0.32–0.36 cm position RMSE**, **0.23°–0.26° attitude RMSE**, **100.0% $3\sigma$ covariance containment**, and **14.4× peak error suppression** (`16.66 cm → 1.16 cm`) under 50 cm UWB multipath bursts.

---

## 4. 4-Controller Bank & Compiled ISO C11 Firmware SIL (`Flight_Controller_Bank` + `firmware_c_sil/`)

1. **`Baseline_Cascaded_PID`**: Small-angle Euler cascaded PID (calm-air baseline).
2. **`FullState_LQI_15State`**: Hover-linearized 15-state LQI synthesized via a self-contained real ordered Schur CARE solver (`src/solve_care_schur.m`, residual $< 10^{-10}$, zero Control System Toolbox).
3. **`Geometric_SE3_Dual_LESO`**: Global geodesic $SO(3)$ log attitude error, tilt-prioritized yaw blending, physical tilt-gated thrust protection ($b_{3,z} < 0.05$, unlocking immediate upward braking upon crossing horizontal), attitude-priority **Airmode desaturation**, and hardware-faithful post-saturation realizable-wrench anti-windup feedback into dual translational/rotational LESOs with motor-lag-aware bandwidth scaling ($\omega_{o,p} \le 0.28/\tau_m$, $\omega_{o,a} \le 0.34/\tau_m$).
4. **`Embedded_C11_LADRC_SIL`**: Single-precision IEEE-754 mirror of `firmware_c_sil/gustbreak_ladrc_c11.c` (**400 B static RAM**: `108 B` state + `292 B` params, **0 B heap**, exact discrete pole placement $\beta = e^{-\omega_o \Delta t}$, $l_1 = 1-\beta^2$, $l_2=(1-\beta)^2/\Delta t$). Compiled with `clang -std=c11 -O2 -ffp-contract=off -Wall -Wextra -Werror -Wshadow -Wundef` and verified tick-by-tick against IEEE-754 `float32` Simulink telemetry:
   - **Rotor RPM Parity**: `0.00096–0.00492 RPM` on CF2X (`0.1207 RPM` worst on Tello near zero-RPM cutoff, `< 0.0006%`); LESO force parity `0.00000–0.00016 mN`.
   - **Sub-Nanosecond WCET Audit**: Hardware monotonic counter + 200× pre-cloned state batching measures **45.5 ns mean / 57.9 ns P99 (`0.0007%` of the 8,333 µs 120 Hz budget)**.

---

## 5. Unmodeled Plant-Uncertainty Monte Carlo Framework (`scripts/run_monte_carlo_robustness.m`)

`Quadrotor_6DOF_Plant` accepts independent physical plant parameters (`cfg.p_drone_plant`, `cfg.plant_motor_tau`) decoupled from nominal controller parameters (`cfg.p_drone`). Across **30 randomized Simulink trials** (15 CF2X + 15 Tello, `use_ekf = 1`) with unmodeled $\pm 15\%$ mass, $\pm 15\%$ inertia, $\pm 20\%$ motor lag, random `150°–178°` inverted releases, and 3× 100 ms 50 cm UWB NLOS bursts, GustBreak achieves **30 / 30 (100.0%) survival**, **2.98 cm median RMSE**, **3.31 cm P95 RMSE**, and **+0.10 m worst-case altitude clearance**.

---

## 6. Simulink Hierarchy Diagram

```text
gustbreak_windwall_sil.slx  (Fixed-step ode4 @ 240 Hz, Wind-Wall / ES-EKF / Controllers @ 120 Hz)
├── Mission_Reference_Generator        (Hover & C^2 Agile 3D Figure-8)
├── Programmable_WindWall_DigitalTwin  (64-fan Staggered vs Sync Twin + Convective Delay + 3x Dryden Filters)
├── Sensor_Suite_and_EKF               (MEMS/UWB/Optical-Flow Noise + 12-State Joseph ES-EKF + Chi^2 Gate)
├── Flight_Controller_Bank             (PID | 15-State LQI | Geometric SE(3)+Dual-LESO | Embedded C11 SIL)
├── Quadrotor_6DOF_Plant               (Uncertain Plant Params + Motor Lag + Aero Gust Wrench + 6-DOF EOM)
└── Telemetry_and_Scopes               (22 SimulationOutput Loggers incl. 3-Sigma EKF Diag + 5 Live Scopes)
```
