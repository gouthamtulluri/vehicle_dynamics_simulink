# Vehicle Dynamics MBD & Yaw-Stability Control (Simulink)

Model-Based Design (MBD) and Model-in-the-Loop (MiL) verification pipeline for a nonlinear 2-DOF Pacejka bicycle plant and a closed-loop LQR Direct Yaw-Moment Controller (ESC/DYC) in MATLAB/Simulink. Mirrors the physics and parameters of [`veh-dyn-sysid`](../veh-dyn-sysid) to machine precision, validates multi-speed linearized state-space dynamics against analytical theory, and verifies low-friction spin-out prevention under an FMVSS-126-style Sine-with-Dwell maneuver.

Assumptions: constant longitudinal speed (`v_x`), no load transfer, fixed-step RK4 (`ode4`, `dt = 0.01 s`), ISO sign conventions (`alpha > 0 -> Fy > 0`), and onboard road-friction estimate (`veh.mu`) for reference yaw-rate bounding.

![Low-mu FMVSS-126 Sine-with-Dwell closed-loop verification](figures/ysc_low_mu.png)

0.7 Hz Sine-with-Dwell (`±4.6°` road-wheel angle, 0.5 s dwell, `v_x = 25 m/s`) on low-friction asphalt (`μ = 0.45`). Open-loop rear-axle saturation drives a `43.07°` spin-out after Completion of Steer (COS); closed-loop DYC bounds sideslip to `4.06°` and tracks the friction-bounded reference path using `3505.5 Nm` peak yaw moment.

## Plant & Controller Formulation

State vector $x = [v_y,\, r,\, \psi,\, X,\, Y]^T$ at constant $v_x$ with external direct yaw moment $M_z$:

$$\dot{v}_y = \frac{F_{yf}\cos\delta + F_{yr}}{m} - v_x r, \qquad \dot{r} = \frac{l_f F_{yf}\cos\delta - l_r F_{yr} + M_z}{I_z}$$

Slip angles (ISO sign convention, $\alpha > 0 \Rightarrow F_y > 0$) and Pacejka Magic Formula lateral tire forces:

$$\alpha_f = \delta - \mathrm{atan2}(v_y + l_f r,\, v_x), \qquad \alpha_r = -\mathrm{atan2}(v_y - l_r r,\, v_x)$$

$$F_y(\alpha) = D \sin\left(C \arctan\left(B\alpha - E\left(B\alpha - \arctan(B\alpha)\right)\right)\right)$$

Friction-bounded steady-state target yaw rate ($\eta = 0.85$):

$$r_{\mathrm{ref}} = \mathrm{sat}\!\left(\frac{v_x}{L + K_{us} v_x^2}\,\delta_f,\;\; \pm\,\eta\frac{\mu g}{v_x}\right), \qquad K_{us} = \frac{m(l_r C_{\alpha r} - l_f C_{\alpha f})}{L\, C_{\alpha f} C_{\alpha r}}$$

LQR state-feedback yaw-moment command and actuator dynamics ($\tau = 0.04\text{ s}$, $\lvert M_z \rvert \le 4000\text{ Nm}$, $\lvert \dot{M}_z \rvert \le 40{,}000\text{ Nm/s}$):

$$M_{z,\mathrm{cmd}} = -k_{v_y} v_y - k_r (r - r_{\mathrm{ref}}), \qquad G_{\mathrm{act}}(s) = \frac{1}{\tau s + 1}$$

## Model Architecture & Interface Contracts

- **Typed Bus Boundaries (`init_buses.m`):** Subsystem interfaces are enforced with `Simulink.Bus` definitions (`DriverCmdBus`, `ActuatorBus`, `VehStateBus`) and compile-time `BusObjectLabelMismatch = error`.
- **Explicit State Naming:** All five continuous integrators (`v_y`, `r`, `psi`, `X`, `Y`) carry explicit state attributes for deterministic Jacobian extraction and ordering during linearization.
- **Modular Plant & Native-Block Controller:** `Vehicle_2DOF_Plant` is separated into `Slip_Angles`, `Pacejka_Tires`, `Chassis_Dynamics`, and `Kinematics_Pose`. `Yaw_Stability_Controller` uses native Simulink blocks (`Bus Selector`, `Saturation Dynamic`, `Gain`, `Sum`, `Transfer Fcn`, `Saturation`, `Rate Limiter`) gated by a top-level `ysc_enable` (`0`/`1`) A/B bypass switch.

## Plant Parity Verification

Open-loop Simulink output (`models/vehicle_2dof_plant.slx`) is verified against the Python RK4 golden reference (`data/golden_ref_ramp.csv`, 401 samples, `dt = 0.01 s`, `v_x = 25 m/s`, `μ = 0.85`). All six `VehStateBus` channels (`v_y`, `r`, `psi`, `X`, `Y`, `a_y`) pass the automated `< 1e-10` assertion gate at machine precision (`~1e-16`), and disabling the controller in the closed-loop model (`ysc_enable = 0`) preserves exact open-loop parity (`max |ref.r - r| = 7.216e-16 rad/s`, `max |M_z| = 0.0 Nm`).

![Python vs. Simulink 2-DOF Pacejka plant parity](figures/plant_parity.png)

## Multi-Speed Linearization & Eigenvalue Analysis

`scripts/verify_linearization.m` extracts continuous-time Jacobians (`Ts == 0`) from the nonlinear Pacejka plant at straight-line trim across `15, 25, 35 m/s` and cross-checks all four matrices $(A, B, C, D)$ and steady-state yaw-rate gain $G_r = r_{ss}/\delta_f$ against the analytical 2-DOF bicycle state-space model (`K_us = 1.281e-03 rad/(m/s²)`, characteristic speed `v_ch ≈ 46.8 m/s`):

| $v_x$ [m/s] | Max Err $A$ | Max Err $B$ | Max Err $C$ | Max Err $D$ | $G_r$ [1/s] (Err) | Poles [1/s] | $\zeta$ [—] |
|---|---|---|---|---|---|---|---|
| 15.0 | 3.257e-08 | 1.950e-07 | 2.689e-08 | 1.950e-07 | 4.857 (2.009e-09) | $-6.613 \pm 2.010j$ | 0.9568 |
| 25.0 | 1.954e-08 | 1.950e-07 | 1.613e-08 | 1.950e-07 | 6.943 (6.838e-09) | $-3.968 \pm 2.076j$ | 0.8861 |
| 35.0 | 1.396e-08 | 1.950e-07 | 1.152e-08 | 1.950e-07 | 8.010 (1.274e-08) | $-2.834 \pm 2.093j$ | 0.8044 |

![Multi-speed pole migration, damping ratio, and steady-state yaw-rate gain](figures/linear_analysis.png)

- **Analytical parity:** All linearized matrices agree with theory to $10^{-8}\text{–}10^{-7}$ across speed, verifying Pacejka zero-slip slopes ($C_\alpha = B C D$), sign conventions, and $M_z$ input scaling.
- **Speed-dependent damping:** Complex conjugate poles migrate rightward toward the imaginary axis as $v_x$ increases from `15` to `35 m/s`, dropping lateral-yaw damping ratio monotonically from $\zeta = 0.9568$ to $0.8044$.
- **Steady-state handling:** Linearized `dcgain` points match the analytical $G_r(v_x)$ curve to $10^{-9}\text{–}10^{-8}$, confirming mild understeer ($K_{us} > 0$).

## Closed-Loop LQR Design & Low-$\mu$ Verification

LQR gains are computed once at nominal dry conditions (`v_x = 25 m/s`, `μ = 0.85`) using $B_{M_z} = [0,\, 1/I_z]^T$, $Q = \mathrm{diag}(10^3,\, 10^6)$, and $R = 10^{-3}$, yielding $K = [k_{v_y},\, k_r] = [147.8\text{ Nm/(m/s)},\; 22407.0\text{ Nm/(rad/s)}]$. Closed-loop linear damping at `25 m/s` increases from $\zeta = 0.886$ (open-loop) to $\zeta = 1.000$ (critically/overdamped).

Keeping controller gains fixed at dry calibration, `scripts/verify_ysc_low_mu.m` drops tire-road friction to `μ = 0.45` (recomputing Pacejka $D_f, D_r$) and runs a 6.0 s A/B FMVSS-126 Sine-with-Dwell test (`0.7 Hz`, `0.5 s` dwell, `±0.08 rad` road-wheel angle):

| Scenario | Condition | Mode | Yaw-Rate RMS Err [rad/s] | Peak $\lvert \beta \rvert$ [deg] | Peak $\lvert M_z \rvert$ [Nm] |
|---|---|---|---|---|---|
| Dry Ramp (`golden_ref_ramp.csv`) | `μ = 0.85`, `v_x = 25 m/s` | Open-Loop (`ysc_enable = 0`) | 0.0185 | — | 0.0 |
| Dry Ramp (`golden_ref_ramp.csv`) | `μ = 0.85`, `v_x = 25 m/s` | Closed-Loop (`ysc_enable = 1`) | 0.0086 (-53.5%) | — | 340.6 |
| Low-$\mu$ Sine-with-Dwell | `μ = 0.45`, `v_x = 25 m/s` | Open-Loop (`ysc_enable = 0`) | 0.3282 | 43.07 | 0.0 |
| Low-$\mu$ Sine-with-Dwell | `μ = 0.45`, `v_x = 25 m/s` | Closed-Loop (`ysc_enable = 1`) | **0.0446 (-86.4%)** | **4.06 (-90.6%)** | **3505.5** |

- **Spin-out prevention:** Under open-loop control, yaw rate stays pinned near `-0.40 rad/s` well past COS (`t = 2.43 s`) as sideslip diverges to `43.07°`. Closed-loop ESC returns yaw rate to `0 rad/s` within `~0.35 s` of COS and caps sideslip at `4.06°`.
- **Actuator headroom:** Peak yaw moment reaches `3505.5 Nm` (~88% of the `±4000 Nm` ceiling) at the steering reversal without rail saturation and decays cleanly to `0 Nm` once straight-line stability is restored.

## Structure

```text
models/
  vehicle_2dof_plant.slx        # open-loop 2-DOF Pacejka plant with typed Bus interfaces
  vehicle_ysc_closed_loop.slx   # closed-loop plant + LQR Yaw_Stability_Controller + A/B switch
scripts/
  init_params.m                 # vehicle parameters (1:1 with veh-dyn-sysid) and golden-ref loader
  init_buses.m                  # Simulink.Bus definitions (DriverCmdBus, ActuatorBus, VehStateBus)
  init_controller.m             # dry-calibrated LQR gain synthesis, actuator limits, OL/CL check
  verify_plant_parity.m         # 6-channel Python-vs-Simulink parity assertions and proof figure
  verify_linearization.m        # multi-speed linearization, analytical cross-check, and s-plane plots
  verify_ysc_low_mu.m           # low-mu FMVSS-126 Sine-with-Dwell A/B verification and 3x2 figure
data/
  golden_ref_ramp.csv           # Python RK4 open-loop reference trajectory (401 samples, dt = 0.01 s)
figures/
  plant_parity.png              # Python vs. Simulink state overlay and machine-precision residuals
  linear_analysis.png           # s-plane pole migration, damping ratio vs. speed, and G_r overlay
  ysc_low_mu.png                # low-mu Sine-with-Dwell steering, r, beta, M_z, and trajectory plots

```

## Usage

Requires MATLAB, Simulink, Control System Toolbox (`ss`, `damp`, `dcgain`, `lqr`), and Simulink Control Design (`linio`, `linearize`). Run from the repository root:

```matlab
run('scripts/verify_plant_parity.m')
run('scripts/verify_linearization.m')
run('scripts/verify_ysc_low_mu.m')
```