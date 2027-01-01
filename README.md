# GustBreak: Programmable Wind-Wall Digital Twin & GenAI Adversarial UAV Stabilization · 错时风墙数字孪生与 GenAI 红蓝抗风飞控免疫平台

[![MathWorks Global Student Challenge 2026](https://img.shields.io/badge/MathWorks-Global_Student_Challenge_2026-0076a8?style=for-the-badge)](https://www.mathworks.com/)
[![Category: Drones](https://img.shields.io/badge/Category-Drones-10b981?style=for-the-badge)](#)
[![MATLAB & Simulink](https://img.shields.io/badge/MATLAB_%26_Simulink-R2026b_Base_Only-f59e0b?style=for-the-badge)](#reproducibility)
[![ISO C11 SIL](https://img.shields.io/badge/Embedded_SIL-ISO_C11_Float32_Verified-38bdf8?style=for-the-badge)](#3-compiled-iso-c11-embedded-firmware-sil--sub-ns-wcet)
[![License: MIT](https://img.shields.io/badge/License-MIT-6366f1?style=for-the-badge)](LICENSE)

> **English Summary**: **GustBreak** is a zero-extra-toolbox **MATLAB & Simulink + Generative AI** engineering platform for the *MathWorks Global Student Challenge 2026* (Drones Category, inspired by Challenge Project #230). It co-simulates an **8×8 programmable multi-fan wind-wall digital twin** (block-supercell temporal staggering achieving **2.75×–4.00× faster gust fronts**), a **120 Hz 12-state Error-State EKF** (Joseph covariance + Mahalanobis $\chi^2$ UWB outlier gate), a **4-controller bank including compiled ISO C11 embedded LADRC firmware SIL verification** (`400 B` static RAM, `45.5 ns` mean tick), a **4-round live GenAI Red-Team / Blue-Team Chaos Immunity loop** behind a deterministic **Physical Anti-Hallucination Gate**, and a **30-trial Monte Carlo plant-uncertainty stress suite** (`30/30` survival under $\pm 15\%$ mass/inertia & $\pm 20\%$ motor-lag perturbations).
>
> **中文简介**：本项目面向 *MathWorks Global Student Challenge 2026*（无人机赛道），仅依赖基础 MATLAB 与基础 Simulink（零额外工具箱、零未发表实验室数据），构建了「**8×8 可编程错时风墙数字孪生 × 120 Hz 12 状态误差态 ES-EKF（Joseph 协方差 + 马氏距离离群值门控）× 四控制器与编译态 ISO C11 嵌入式飞控 SIL 对拍 × 带物理防幻觉门禁的 GenAI 红蓝混沌免疫闭环 × 30 组蒙特卡洛参数不确定性压测**」全栈仿真与验证平台。

---

## Key Verified Results at a Glance

| Engineering Pillar | Verified Quantitative Result |
| :--- | :--- |
| **8×8 Wind-Wall Temporal Staggering** | **3.41× faster** gust-front rise time ($0.22\text{ s}$ vs $0.77\text{ s}$ sync baseline) with **3.2% spatial CV** inside Simulink |
| **7-Scenario CF2X (27 g) Benchmark** | **100% survival (7/7)**, **1.29–3.08 cm RMSE** vs PID (49–151 cm) & LQI (crash on 168° upset), **0.79 m** W6 clearance, LESO force correlation **$r = 0.982$–$0.996$** |
| **87 g Tello-Class Zero-Retuning Portability** | **100% survival (4/4)** across 3.2× mass & 1.47× motor lag; recovers 168° inverted drop at **3.07 cm RMSE (+0.59 m clearance)** where PID & LQI crash |
| **120 Hz 12-State Error-State EKF** | **0.32–0.36 cm pos RMSE** & **0.23°–0.26° attitude RMSE** with **100.0% $3\sigma$ covariance containment**; Mahalanobis $\chi^2$ gate cuts 50 cm UWB NLOS spikes **14.4×** (`16.66 cm → 1.16 cm`, `36/36` outlier ticks blocked) |
| **Compiled ISO C11 Firmware SIL (`clang -O2`)** | Strict IEEE-754 float32 parity (**0.00096–0.00492 RPM** on CF2X, **0.1207 RPM** worst across all 4 suites = `< 0.0006%`, **0.00000–0.00016 mN** LESO diff); **45.5 ns mean / 57.9 ns P99** (`0.0007%` of 120 Hz budget); **400 B static RAM / 0 B heap** |
| **GenAI Red/Blue Chaos Immunity Loop** | Live **`deepseek-v4.1-flash-1214` (`reasoning_effort=high`, 8/8 cloud calls, 19,376 tokens)** + Physical Gate (rejects 2/2 hallucinations); cures R3 dual-UAV 168° crash → **3.19 cm (+0.79 m) / 3.17 cm (+0.60 m)** with **MPS 0.967–1.000** |
| **30-Trial Monte Carlo Robustness Suite** | **30 / 30 survival (100.0%)** across unmodeled **$\pm 15\%$ mass/inertia**, **$\pm 20\%$ motor lag**, random `150°–178°` inverted drops & 50 cm UWB multipath bursts (**2.98 cm median**, **3.31 cm P95**, **0.10 m** worst clearance) |
| **Automated Verification Suite** | **20 / 20 `matlab.unittest` tests PASSED** in a single `run_all` command (~93 s total) |

---

## 1. Hierarchical 6-Subsystem Simulink Architecture

![Top-Level Simulink Model](docs/assets/simulink_top_level.png)

Inside [`models/gustbreak_windwall_sil.slx`](models/gustbreak_windwall_sil.slx) (Fixed-step `ode4` @ 240 Hz plant, 120 Hz discrete Wind-Wall / ES-EKF / Controllers, built programmatically by [`scripts/build_simulink_model.m`](scripts/build_simulink_model.m)):

1. **`Mission_Reference_Generator`**: Analytical hover & $C^2$-smooth agile 3D figure-8 trajectory generator.
2. **`Programmable_WindWall_DigitalTwin`**: Native 8×8 (64-fan) asymmetric-lag wind-wall (`UD_FanVel_Stag_64` + parallel synchronous baseline `UD_FanVel_Sync_64`), Block-Supercell Temporal Staggering (`1x1`..`2x4`), 2D separable Gaussian mixing, native Simulink `Delay` convective advection, and 3× native `Discrete Filter` MIL-F-8785C Dryden turbulence shapers.
3. **`Sensor_Suite_and_EKF`**: Realistic seeded UWB/optical-flow/MEMS-IMU noise + gyro bias feeding a **12-state Error-State EKF** (6-state Pos/Vel KF with Mahalanobis $\chi^2$ UWB outlier gate + 6-state $SO(3)$ quaternion/gyro-bias ES-EKF with Joseph-form covariance & reset Jacobian stored in 7 explicit `Unit Delay` registers; one-switch toggle `cfg.use_ekf = 0 | 1`).
4. **`Flight_Controller_Bank`**: Switchable 4-controller bank — (1) Baseline Cascaded PID, (2) 15-State LQI via base-MATLAB Schur CARE, (3) Geometric $SE(3)$ + Dual Anti-Windup LESO + Airmode Desaturation + physical tilt-gated thrust protection (`b3(3) < 0.05`), (4) Float32 Embedded C11 LADRC SIL mirror.
5. **`Quadrotor_6DOF_Plant`**: Supports independent plant-vs-controller parameter mismatch (`cfg.p_drone_plant`, `cfg.plant_motor_tau`), 1st-order brushless motor lag, blade-flapping H-force, anisotropic bluff-body drag, CoP & spatial shear torques, and 4 continuous Baumgarte-stabilized 6-DOF integrators.
6. **`Telemetry_and_Scopes`**: 22 `SimulationOutput` loggers (including real-time ES-EKF $3\sigma$ bounds, gyro-bias estimate, and Mahalanobis NIS) + 5 live Simulink Scopes.

<details>
<summary><b>View Inside Programmable_WindWall_DigitalTwin, Sensor_Suite_and_EKF &amp; Embedded_C11_LADRC_SIL</b></summary>

![Programmable Wind-Wall Subsystem](docs/assets/simulink_windwall_twin.png)
![12-State Error-State EKF Subsystem](docs/assets/simulink_sensor_ekf.png)
![Embedded C11 LADRC SIL Subsystem](docs/assets/simulink_c11_ladrc_sil.png)

</details>

---

## 2. Programmable Wind-Wall Staggering & 4-Controller Benchmark

![Wind-Wall Staggering Physics](docs/assets/fig1_windwall_staggering_physics.png)

![4-Controller Multi-Platform Benchmark](docs/assets/fig2_benchmark_4ctrl_overview.png)

![168-deg Inverted Recovery and 12-State ES-EKF](docs/assets/fig3_inverted_upset_and_ekf.png)

---

## 3. Compiled ISO C11 Embedded Firmware SIL & Sub-ns WCET

To bridge Model-Based Design to real embedded microcontrollers (STM32 / ESP32-S3 / RP2040), [`firmware_c_sil/gustbreak_ladrc_c11.c`](firmware_c_sil/gustbreak_ladrc_c11.c) implements our exact zero-allocation `float32` discrete pole-placement LADRC/LESO + Geometric $SE(3)$ mixer in pure ISO C11 (**400 bytes static RAM**: `108 B` state + `292 B` params, `0 B` heap). [`scripts/run_c_sil_verification.m`](scripts/run_c_sil_verification.m) compiles it with `-std=c11 -O2 -ffp-contract=off -Wall -Wextra -Werror -Wshadow -Wundef`, pipes exact IEEE-754 `float32` 120 Hz Simulink closed-loop telemetry through the native binary, and verifies bit-accurate parity and sub-nanosecond-resolved wall-clock WCET:

![C11 Embedded Firmware SIL Parity and Sub-ns WCET](docs/assets/fig4_c11_sil_parity_and_wcet.png)

---

## 4. Generative AI Red-Team / Blue-Team Chaos Immunity Loop

Instead of using GenAI merely to draft boilerplate scripts, GustBreak operationalizes a **4-round adversarial co-evolution loop** ([`genai_redteam/run_redblue_campaign.m`](genai_redteam/run_redblue_campaign.m)):

- **Red-Team Agent** synthesizes worst-case programmable Wind-Wall staggering/vortex/inverted-drop attacks under realistic ES-EKF noise.
- **Physical Anti-Hallucination Gate** ([`genai_redteam/physical_gate.m`](genai_redteam/physical_gate.m)) intercepts and rejects unphysical LLM wind commands (e.g. `overdrive = 7.5`, `PWM = 1.35`) and Schur/motor-lag unstable gains (`obs_bw = 68 rad/s`) before Simulink execution.
- **Simulink Deterministic Oracle** executes ground-truth 6-DOF closed-loop physics on both 27 g CF2X and 87 g Tello.
- **Blue-Team Agent** diagnoses failure telemetry, synthesizes minimal structural & gain patches, and verifies **Bounded Regression** (**Mission Preservation Score `0.967–1.000` >= `0.95` floor** across all 4 rounds).
- **Verified Live Cloud Run + Zero-Key Offline Replay**: All archived Red/Blue proposals in `results/` were generated live via native MATLAB `webwrite()` against **`deepseek-v4.1-flash-1214`** with **`reasoning_effort = "high"`** (8/8 cloud calls, 19,376 tokens, zero fallbacks, zero hardcoded secrets). When `GUSTBREAK_LLM_API_KEY` is unset, `run_redblue_campaign` deterministically re-verifies the archived live proposals against the live Simulink Oracle so judges reproduce every metric offline with zero credentials.

![GenAI Red-Team Blue-Team Chaos Immunity Dashboard](docs/assets/fig5_genai_redblue_immunity.png)

![Agile Figure-8 Through Staggered Vortex Corridor](docs/assets/fig6_agile_vortex_corridor_3d.png)

See [`docs/GENAI_REDTEAM_WORKFLOW.md`](docs/GENAI_REDTEAM_WORKFLOW.md) and [`prompts/`](prompts/) for complete audit logs and prompt contracts.

---

## 5. 30-Trial Monte Carlo Plant-Uncertainty & Mahalanobis Outlier Rejection

To prove zero cherry-picking beyond nominal parameters, [`scripts/run_monte_carlo_robustness.m`](scripts/run_monte_carlo_robustness.m) runs **30 randomized closed-loop Simulink trials** (15 CF2X + 15 Tello, `use_ekf = 1`) injecting unmodeled **$\pm 15\%$ mass**, **$\pm 15\%$ inertia**, and **$\pm 20\%$ motor lag** mismatch into the 6-DOF plant (unknown to the controller), randomized `150°–178°` inverted release orientations, independent Dryden turbulence seeds, and **3× 100 ms 50 cm UWB NLOS multipath bursts**:

- **Survival**: **30 / 30 (100.0%)** across both 27 g CF2X and 87 g Tello (**median RMSE 2.98 cm**, **P95 3.31 cm**, **max 3.36 cm**, **worst min-Z clearance +0.10 m**).
- **Mahalanobis $\chi^2$ Outlier Gate A/B**: Cuts peak ES-EKF position error under 50 cm UWB multipath bursts from **16.66 cm → 1.16 cm** (**14.4× suppression**, `36/36` outlier ticks blocked) with **100.0% $3\sigma$ covariance containment**.

![Monte Carlo Robustness and Mahalanobis Outlier Rejection](docs/assets/fig7_monte_carlo_robustness.png)

---

## 6. Interactive Offline 3D Wind-Wall & Drone Replay Cockpit (White-Blue Edition)

Open [`docs/interactive_replay/gustbreak_3d_replay.html`](docs/interactive_replay/gustbreak_3d_replay.html) directly in any modern web browser (zero install, zero CDN dependencies) to inspect real 30 Hz logged Simulink trajectories in a clean white-blue engineering cockpit — featuring depth-sorted solid 3D quadrotors & 64-fan ducted wind-wall, Staggered vs Sync Pitot scope, LESO force tracking, Red/Blue Round 3 before-vs-after Tello 168° recovery, and embedded live LLM, ISO C11 SIL, and Monte Carlo audit ledgers.

---

## 7. Reproducibility & Repository Structure

### One-Command Full Reproduction (MATLAB R2026b Base + Simulink Base Only)

```matlab
>> run_all
```

Or open the interactive MATLAB Live Script:

```matlab
>> open main_demo.mlx
```

Or open the native Simulink model directly and press **Run** (`PreLoadFcn` auto-initializes all workspace variables):

```matlab
>> open_system('models/gustbreak_windwall_sil.slx')
```

### Repository Map

```text
gustbreak-windwall-simulink-genai/
├── run_all.m                          # One-command build, 54-run benchmark, C11 SIL, Red/Blue, 30-trial MC & 20 tests
├── main_demo.mlx                      # Interactive MATLAB Live Script walkthrough
├── models/
│   └── gustbreak_windwall_sil.slx     # 6-subsystem native hierarchical Simulink model (with 12-State ES-EKF)
├── src/                               # Drone physics, 8x8 Wind-Wall config, Schur CARE, Dryden, metrics
├── firmware_c_sil/                    # Pure ISO C11 float32 embedded LADRC firmware & sub-ns WCET SIL harness
├── genai_redteam/                     # Physical Anti-Hallucination Gate, LLM Gateway & 4-round Red/Blue engine
├── scripts/                           # Simulink builder, benchmark, C11 SIL, Monte Carlo, 7 figures, HTML replay
├── tests/                             # 20 automated matlab.unittest verification checks
├── prompts/                           # Transparent GenAI physics, Red-Team & Blue-Team prompt contracts
├── docs/
│   ├── ARCHITECTURE.md                # Full mathematical, ES-EKF, C11 SIL & Simulink MBD specification
│   ├── GENAI_REDTEAM_WORKFLOW.md      # GenAI Red/Blue audit & hallucination rejection evidence
│   ├── assets/                        # 7 Simulink diagrams + 7 publication-grade 300-DPI figures
│   └── interactive_replay/            # Self-contained offline 3D HTML5 Wind-Wall & Drone replay cockpit
└── results/                           # Verified CSV/JSON/MD scorecards, C11 SIL, Monte Carlo & Red/Blue traces
```

---

## License & Data Governance

Released under the [MIT License](LICENSE). All wind-wall profiles, turbulence realizations, UAV parameters, and telemetry logs are **100% synthetic analytical / open-source physics** — containing zero unpublished laboratory measurement datasets, zero personal credentials, and zero third-party proprietary toolboxes.
