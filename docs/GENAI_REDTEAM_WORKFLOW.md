# Generative AI Red-Team / Blue-Team Chaos Immunity Workflow

Rather than using Generative AI solely as a one-off code assistant, **GustBreak** embeds GenAI directly into a **closed-loop adversarial verification architecture** — adapting the *Red-Team Attack → Physical Gate → Deterministic Simulink Oracle → Blue-Team Patch → Bounded Regression* paradigm to nonlinear UAV flight control.

---

## 1. Closed-Loop Architecture

```text
  [Red-Team GenAI Agent] ──(JSON Wind-Wall Schedule)──▶ [Physical Anti-Hallucination Gate]
                                                               │ (Rejects unphysical PWM / MIL-F-8785C / envelope violations)
                                                               ▼
  [Blue-Team GenAI Agent] ◀──(Failure Telemetry JSON)── [Simulink Deterministic Oracle (.slx)]
          │                                                    ▲
          └──(Structured Control Patch)──▶ [Physical Gate] ────┘
                                                 │
                                     [Bounded Regression Suite]
                              (Mission Preservation Score MPS >= 0.95)
```

- **Live LLM Gateway + Offline Judge Replay (`genai_redteam/llm_gateway.m`)**:
  - Connects natively from MATLAB via `webwrite()` (zero extra toolboxes) to any OpenAI-compatible chat completions endpoint when `GUSTBREAK_LLM_API_KEY` is set in the environment (zero hardcoded keys anywhere in the repository).
  - Configured by default to prefer **`deepseek-v4.1-flash-1214`** with automatic fallback to **`deepseek-v4.1-flash-1017`** and high reasoning intensity (`GUSTBREAK_LLM_REASONING_EFFORT=high`).
  - Defaults gracefully to deterministic structured policy replay when `GUSTBREAK_LLM_API_KEY` is unset so any judge can reproduce every round offline with zero credentials.

---

## 2. Physical Anti-Hallucination Gate Audit (`genai_redteam/physical_gate.m`)

Every GenAI proposal is intercepted by deterministic physical, MIL-F-8785C boundary-layer anisotropy, micro-UAV thrust-envelope, and discrete-time Schur stability invariants BEFORE reaching Simulink:

| Rejected Draft ID | Agent Role | Violated Physical / Control Invariants | Gate Verdict |
| :--- | :--- | :--- | :---: |
| `RED_HALLUCINATION_01` | Red-Team Adversary | `peak_duty = 1.35 > 0.85`, `overdrive_gain = 7.5 > 3.0`, `stagger_dt = 0.002 < 0.015 s`, `shear_gain = 1.4 > 0.80`, `dryden_sigma = 4.5 > 2.2 m/s`, vertical `sigma_w = 2.0 > 0.70 m/s` (MIL-F-8785C), combined peak wind `22.28 > 10.5 m/s` | **REJECTED (7 violations)** |
| `BLUE_HALLUCINATION_02` | Blue-Team Patcher | `kp_pos = 32 > 24`, `obs_bw_pos = 55 rad/s` ($\omega_o\Delta t = 0.458 > 0.35$ & $\omega_o\tau_m = 1.21 > 0.45$), `obs_bw_att = 68 rad/s` (violates Schur & Tello 22 ms motor-lag margin) | **REJECTED (5 violations)** |

*Real-world engineering discovery during live Red-Teaming*: On our initial live cloud run, `deepseek-v4.1-flash-1214` (high reasoning) exploited missing cross-field bounds by simultaneously setting `peak_duty = 0.82` and vertical Dryden $\sigma_w = 2.2\text{ m/s}$ ($\sigma_w > \sigma_u$, violating MIL-F-8785C ground-effect anisotropy and exceeding the 27 g CF2X thrust-to-weight envelope at 12.86 m/s). Adding these two exact aerodynamic invariants to `physical_gate.m` forced all subsequent live adversarial attacks to stay physically realizable while still crashing naive controllers.

Full structured JSON audit log: [`results/anti_hallucination_audit.json`](../results/anti_hallucination_audit.json).

---

## 3. Verified Live Cloud 4-Round Red-Team / Blue-Team Evolution (12-State ES-EKF = ON)

Proposals generated live via MATLAB `webwrite()` against **`deepseek-v4.1-flash-1214`** (`reasoning_effort = "high"`, **8 / 8 live cloud calls**, **19,376 total tokens**, **62.05 s total LLM latency**, **zero fallbacks**) and deterministically verified against the upgraded 12-State ES-EKF Simulink Oracle. Starting from an initial naive AI-drafted controller (`v0_naive`: no DOB, no anti-windup, no Airmode, no geodesic tilt-priority), four escalating adversarial Wind-Wall attacks expose and permanently harden every failure mode across both **27 g CF2X** and **87 g Tello**:

| Round | Red-Team Wind-Wall Attack (ES-EKF ON) | Before Patch (CF2X / Tello) | Live Blue-Team Patch (`deepseek-v4.1-flash-1214`, `high`) | After Patch (CF2X / Tello / C11-SIL) | Bounded Regression MPS | Live Cloud Request IDs (Red / Blue) |
| :---: | :--- | :---: | :--- | :---: | :---: | :--- |
| **R1** | `ATK-R1`: 2×2 Overdrive Fast-Front Wind-Wall | 53.90 cm / 40.83 cm | `PATCH-B1`: Enable Dual-Channel LESO + Realizable-Wrench Anti-Windup + moderate gains | **3.07 cm / 2.46 cm / 3.30 cm** | **1.000** | `81bf7a73...` / `8a07271d...` |
| **R2** | `ATK-R2`: 2×4 Annular Shear-Vortex + Dryden + Updraft | 5.31 cm / 4.25 cm | `PATCH-B2`: Motor-Lag-Aware Observer Scaling ($0.28/\tau_m, 0.34/\tau_m$) + higher outer stiffness | **3.55 cm / 3.43 cm / 3.69 cm** | **1.000** | `92753ce7...` / `8d6efa03...` |
| **R3** | `ATK-R3`: Coupled 168°/80° Gimbal-Lock Drop in Wind-Wall | **CRASH** (-3.58 m) / **CRASH** (-20.58 m) | `PATCH-B3`: Geodesic $SO(3)$ Log Error + Tilt-Prioritized Yaw Blending + Airmode Desaturation + saturation-relieved gains | **3.19 cm (+0.79 m) / 3.17 cm (+0.60 m) / 3.30 cm** | **0.967** | `28b5fdde...` / `43447f58...` |
| **R4** | `ATK-R4`: Agile 3D Figure-8 in Staggered Vortex-Dryden Corridor | 3.39 cm / 3.32 cm | `PATCH-B4`: Zero-Retune Agile Trajectory Immunity & Float32 C11 SIL Verification | **3.39 cm / 3.32 cm / 3.52 cm** | **0.978** | `0699f8f0...` / `4ba290e7...` |

Full machine-readable trace (including real cloud request IDs, latency, token breakdowns, and reasoning excerpts — with zero API keys): [`results/redblue_campaign_trace.csv`](../results/redblue_campaign_trace.csv) & [`results/redblue_campaign_trace.json`](../results/redblue_campaign_trace.json).

---

## 4. Reproducible Prompt Contracts

All structured system and agent prompt contracts are preserved transparently under [`prompts/`](../prompts/):
- [`prompts/01_physics_and_frames_contract.md`](../prompts/01_physics_and_frames_contract.md)
- [`prompts/02_redteam_windwall_adversary_prompt.md`](../prompts/02_redteam_windwall_adversary_prompt.md)
- [`prompts/03_blueteam_control_patcher_prompt.md`](../prompts/03_blueteam_control_patcher_prompt.md)
