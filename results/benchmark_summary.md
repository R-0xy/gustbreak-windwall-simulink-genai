# GustBreak Simulink Co-Simulation Benchmark Summary

## 1. Primary Platform: Crazyflie 2.x (27 g, 120 Hz Control / 240 Hz RK4 Plant)

| Scenario | Baseline PID | 15-State LQI | **Geo SE(3)+LESO** | **Embedded C11 SIL** | Wall Speedup | LESO Force Corr |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| W1: Synchronous Wind-Wall Step (1x1 Baseline) | 57.94 cm | 7.74 cm | **1.29 cm** | **1.38 cm** | 1.00x | 0.996 |
| W2: Staggered Fast-Front Wind-Wall (2x2 Overdrive) | 70.55 cm | 9.62 cm | **2.01 cm** | **2.15 cm** | 3.41x | 0.990 |
| W3: Staggered Pulse + Active Braking (2x4 Supercell) | 49.10 cm | 11.86 cm | **2.93 cm** | **3.14 cm** | 2.75x | 0.984 |
| W4: Annular Shear-Vortex Donut Wind-Wall | 132.90 cm | 10.57 cm | **2.86 cm** | **3.00 cm** | 0.99x | 0.982 |
| W5: Composite Staggered Wind-Wall + Dryden + Updraft | 79.20 cm | 9.55 cm | **2.04 cm** | **2.16 cm** | 4.00x | 0.982 |
| W6: 168-deg Inverted Gimbal-Lock Drop in Staggered Wind-Wall | 73.13 cm | Crash/Flip (16.9 cm) | **3.08 cm** | **3.20 cm** | 4.38x | 0.902 |
| W7: Agile 3D Figure-8 in Staggered Shear-Vortex Corridor | 151.43 cm | 11.71 cm | **2.36 cm** | **2.48 cm** | 2.30x | 0.992 |

## 2. Realistic Noisy Sensors + 120 Hz EKF Suite (CF2X, `use_ekf = 1`)

| Scenario | Geo SE(3)+LESO (EKF) | Embedded C11 SIL (EKF) | EKF Pos RMSE | EKF Att RMSE |
| :--- | :---: | :---: | :---: | :---: |
| W2: Staggered Fast-Front Wind-Wall (2x2 Overdrive) | **2.00 cm** | **2.13 cm** | 0.33 cm | 0.23 deg |
| W4: Annular Shear-Vortex Donut Wind-Wall | **2.87 cm** | **3.01 cm** | 0.33 cm | 0.23 deg |
| W5: Composite Staggered Wind-Wall + Dryden + Updraft | **2.07 cm** | **2.19 cm** | 0.32 cm | 0.26 deg |
| W6: 168-deg Inverted Gimbal-Lock Drop in Staggered Wind-Wall | **3.12 cm** | **3.23 cm** | 0.34 cm | 0.25 deg |
| W7: Agile 3D Figure-8 in Staggered Shear-Vortex Corridor | **2.36 cm** | **2.48 cm** | 0.36 cm | 0.25 deg |

## 3. Cross-Platform Generalization: 87 g Tello-Class (Zero Manual Retuning)

| Scenario | Baseline PID | 15-State LQI | **Geo SE(3)+LESO** | **Embedded C11 SIL** |
| :--- | :---: | :---: | :---: | :---: |
| W2: Staggered Fast-Front Wind-Wall (2x2 Overdrive) | 56.93 cm | 7.95 cm | **1.93 cm** | **2.21 cm** |
| W4: Annular Shear-Vortex Donut Wind-Wall | 69.73 cm | 8.88 cm | **2.77 cm** | **3.09 cm** |
| W5: Composite Staggered Wind-Wall + Dryden + Updraft | 58.80 cm | 7.82 cm | **1.94 cm** | **2.20 cm** |
| W6: 168-deg Inverted Gimbal-Lock Drop in Staggered Wind-Wall | Crash/Flip (59.6 cm) | Crash/Flip (15.5 cm) | **3.07 cm** | **3.27 cm** |
