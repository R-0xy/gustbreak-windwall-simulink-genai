# Prompt Contract 01: Physics, Frames & Invariants

All MATLAB, Simulink, and ISO C11 code generated or refined with Generative AI MUST obey these strict invariants:
1. **Frames & Units**: ENU World Frame ($\mathbf{g}_W = [0, 0, -9.80665]^T$), FLU Body Frame, SI units (`m, kg, s, N, N·m, rad, RPM`).
2. **Quaternion Kinematics**: Hamilton scalar-first $[q_w, q_x, q_y, q_z]^T$ with right-multiplication $\dot{\mathbf{q}} = \frac{1}{2}\mathbf{q}\otimes[0;\boldsymbol{\omega}_B] + 20(1-\|\mathbf{q}\|^2)\mathbf{q}$.
3. **Wind-Wall Physics Gate**: `base_duty in [0.05, 0.45]`, `peak_duty in [0.25, 0.85]`, `overdrive_gain in [1.0, 3.0]`, `stagger_dt in [0.015, 0.15] s`, `supercell_id in {1..5}`.
4. **Controller & Observer Stability Gate**: Discrete LESO bandwidth satisfies $\omega_o \Delta t \le 0.35$ and motor-lag phase margin $\omega_{o,p}\tau_m \le 0.45$, $\omega_{o,a}\tau_m \le 0.55$.
5. **Embedded C11 SIL Contract**: Zero dynamic memory allocation, IEEE-754 `float32`, exact discrete pole placement $\beta = e^{-\omega_o \Delta t}$.
