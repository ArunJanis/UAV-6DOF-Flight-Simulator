# Technical Notes

How the simulator works, file by file, in the order the data flows, followed by reference values and the model's simplifications.

## 1. The pipeline

```
aerosondeParams ─► forcesMoments + propulsion ─► rigidBody      (the nonlinear model)
                                     │
            trim / trimMap ◄─────────┤   (Newton solve: forces and moments balance)
                                     │
                 linearize ─► modes  │   (A, B matrices; eigenvalues; textbook checks)
                     │
             designAutopilot ─► lqrCare      (LQR + integral action on the linear model)
                     │
  referenceGenerator ─► autopilot ─► simulate ◄─ drydenModel   (closed-loop, RK4)
                                         │
                               missionMetrics ─► monteCarlo     (robustness)
```

`main.m` runs all of it and writes eight figures plus `results/summary.txt`.

## 2. Conventions

| Item | Convention |
|---|---|
| Inertial frame | NED (north, east, down), flat Earth |
| Body frame | x forward, y right wing, z down, origin at the centre of gravity |
| Simulation state (13) | `[pn pe pd u v w e0 ex ey ez p q r]`, quaternion scalar first |
| Analysis state (12) | `[pn pe pd u v w phi theta psi p q r]`, 3-2-1 Euler angles |
| Controls | `[de da dr dt]`: elevator, aileron, rudder [rad], throttle [0–1] |
| Units | SI and radians everywhere inside the code; degrees only in printouts and plots |

The quaternion form is used for simulation because it has no singularity at ±90° pitch. Euler angles are used for trim and linearisation because the longitudinal/lateral split is defined in those terms. Both call the same force and moment code, so there is only one aircraft model.

## 3. File by file

### Model

**`aerosondeParams.m`**: aircraft data for the Aerosonde UAV, taken from Beard & McLain's textbook supplement. Mass 11 kg, span 2.9 m. Call `updateDerived` after changing mass or inertia, so `J`, `inv(J)` and the aspect ratio stay consistent.

**`forcesMoments.m`**: the aerodynamics.
- Air data comes from the velocity *relative to the air mass*: `Vrel = v_body − (R'·wind + gust)`. That is how wind and turbulence enter the model.
- Lift blends the linear lift curve into flat-plate lift with a sigmoid centred on α₀ = 0.47 rad. This keeps the model well behaved past stall instead of predicting unlimited lift.
- Drag is a parabolic polar: `CD = CDp + CL²/(π e AR)`.
- Lateral forces and moments are linear in β, p, r and the surface deflections, with the usual non-dimensional rates `b·p/(2Va)`.
- The roll moment includes the propeller's reaction torque. This is why the trim has a small aileron deflection (0.34°) even in straight flight.

**`propulsion.m`**: electric motor plus fixed-pitch propeller. The rotor speed is where motor torque equals propeller torque. Because CQ is quadratic in the advance ratio J = 2πVa/(ΩD), the balance is a quadratic in Ω and is solved in closed form (no iteration). Thrust then follows from CT(J). The test `Propeller operating point balances motor and propeller torque` checks the balance to 1e-9.

**`rigidBody.m`**: Newton–Euler equations in body axes:
- `v̇ = F/m − ω × v`
- `ω̇ = J⁻¹(M − ω × Jω)`, written in vector form rather than with the eight Γ constants, which is shorter and harder to get wrong
- `ė = ½ Ω(ω) e`, with the quaternion renormalised after every integration step in `simulate`

Two tests check this file against exact physics. Free fall must match ½gt² (RK4 is exact for a quadratic). A tumbling body with no torque must conserve kinetic energy and angular momentum to 1e-8.

### Trim and linear analysis

**`trim.m`**: finds the steady flight condition for given airspeed Va, flight-path angle γ and turn radius R.
- Unknowns (7): α, φ, θ, δe, δa, δr, δt. Sideslip is fixed at zero, so every turn is coordinated.
- Equations (7): climb rate = Va·sinγ, u̇ = v̇ = ẇ = 0, ṗ = q̇ = ṙ = 0.
- The body rates come from the turn rate ψ̇ = Va·cosγ/R, so φ̇ = θ̇ = 0 holds by construction.

It is a square system, solved with `newtonSolve`, and converges in about 6 iterations to residuals near 1e-15.

**`newtonSolve.m`**: damped Newton–Raphson with a central-difference Jacobian. Each step is halved until the residual norm drops (Armijo condition). If the Jacobian is nearly singular, it falls back to a Levenberg–Marquardt step. It replaces `fsolve`, so no Optimization Toolbox is needed.

**`trimMap.m`**: trims over a 21 × 7 grid of airspeeds and climb angles. Each solve starts from the previous solution (continuation), which keeps it fast and robust. Points outside actuator limits are flagged, not hidden. That is how the plot shows the flight envelope: full throttle limits the top speed and full elevator limits the bottom.

**`linearize.m`**: central-difference Jacobians A = ∂f/∂x and B = ∂f/∂u about a trim point. It extracts the classical sub-models:
- longitudinal: [u w q θ h] with inputs [δe δt]
- lateral: [v p r φ ψ] with inputs [δa δr]

`lin.coupling` measures the off-diagonal blocks. It is 0.006 at cruise, which justifies designing the two autopilot channels separately.

**`modes.m`**: eigenvalues of the 4 × 4 sub-models (altitude and heading only integrate, so they are left out), sorted into the five classical modes. It then checks each against a reduced-order approximation:

| Mode | Approximation used |
|---|---|
| Short period | 2-state w–q model |
| Phugoid | 2-state u–θ model: ωn = √(−g·Zu/u₀), ζ = −Xu/(2ωn) |
| Roll subsidence | λ ≈ Lp |
| Dutch roll | 2-state v–r model |
| Spiral | sign of Clβ·Cnr − Cnβ·Clr |

Note on the phugoid: Lanchester's classic phugoid estimate predicts ζ = 0.068, but the real value is 0.286. Lanchester assumes thrust doesn't change with speed. This electric propeller loses thrust as airspeed rises (Xu = −0.28 1/s), and that adds damping. The u–θ approximation keeps Xu and lands within 5%. Both estimates are printed in `results/summary.txt`.

**`poleSweep.m`**: repeats trim, linearisation and mode identification from 15 to 34 m/s, for the eigenvalue-migration plot.

### Autopilot

**`lqrCare.m`**: solves the continuous algebraic Riccati equation without the Control System Toolbox. It builds the Hamiltonian matrix H = [A, −BR⁻¹Bᵀ; −Q, −Aᵀ], reorders its Schur form so the n stable eigenvalues come first, and takes S = U₂₁U₁₁⁻¹ (Laub's method). The complex Schur form is used because it reorders reliably in both MATLAB and Octave. It returns the Riccati residual, which is about 1e-12 for both autopilot designs. If the Control System Toolbox is installed, a test compares the gain with `lqr` to 1e-6.

**`designAutopilot.m`**: two LQI (LQR with integral action) designs on the 25 m/s linear model:
- longitudinal: 5 states + ∫(h − h_ref) + ∫(Va − Va_ref) → [δe δt]
- lateral: 5 states + ∫(ψ − ψ_ref) → [δa δr]

Weights follow Bryson's rule: Q = diag(1/x_max²), R = diag(1/u_max²), where x_max is the largest acceptable value of each state. This makes tuning physical ("allow 8° of bank error, 10° of aileron"). Pass a struct W to override any limit. The lateral weights were tightened after the first Monte Carlo trial showed gusts pushing bank about 17° past the command.

**`referenceGenerator.m`**: turns step commands into references the aircraft can fly. Climb rate is capped at 3 m/s. Turn rate is capped at 12°/s and also by the 30° bank limit through tanφ = Va·ψ̇/g. Each rate is smoothed with a first-order lag, so commanded bank and pitch change gradually. Without this, a 150° heading step would demand an instant full-aileron roll.

**`autopilot.m`**: the control law is `δ = δ_ff − K·[x − x_ref; z]`.
- Feed-forward δ_ff and the reference α come from interpolating the trim map at the commanded speed and climb angle, so the integrators only have to remove model error.
- In turns, the reference bank, p, q and r come from the coordinated-turn equations.
- Anti-windup is conditional integration: a channel's integrators freeze while any of its actuators is saturated.

### Disturbances and simulation

**`drydenModel.m`**: the MIL-F-8785C Dryden turbulence filters (low altitude; light or moderate). The key detail is discretisation. Driving a continuous filter with `randn` at each step only gives the right variance for very small dt. Van Loan's method computes the exact discrete process noise covariance Qd, so the gust variance is exact for any dt. The test solves the discrete Lyapunov equation and finds the variance matches the specification to 1e-6. `drydenValidation` also compares a 60-minute sample's spectrum (Welch's method, written out by hand) with the theoretical PSD.

**`simulate.m`**: the closed loop at 100 Hz. Each step reads the command, updates the reference and gust, measures airspeed, runs the autopilot, then advances one RK4 step with controls and gust held (zero-order hold, as on a flight computer). After that it renormalises the quaternion, integrates the integrators, and checks for divergence (non-finite state, airspeed outside 5–80 m/s, or ground contact). The plant parameters `P` can differ from those the autopilot was designed with. The Monte Carlo study relies on this.

**`missionMetrics.m`**: tracking errors and a pass/fail verdict. Pass means no divergence, altitude error under 10 m, heading error under 15° and bank under 45°. Sideslip and airspeed are reported but not judged, because in moderate turbulence the gusts alone produce about 5° of sideslip (σv/Va) and 2 m/s of airspeed variation. An autopilot can't remove those, so a fair test shouldn't count them.

**`monteCarlo.m`**: each run scales 14 aerodynamic derivatives by independent uniform factors (±15%) and mass and inertias by ±10%, and uses its own turbulence seed. All random numbers are drawn up front from one master seed. That makes any run repeatable on its own, and `parfor` gives identical results to a plain `for`. Without the Parallel Computing Toolbox, `parfor` simply runs serially.

### Verification helpers

| File | What it proves |
|---|---|
| `validateLinearModel.m` | Linear and nonlinear responses to elevator and aileron doublets agree (NRMSE 0.3–3.5%). The linear model is discretised exactly with `expm`, so any mismatch comes from the linearisation, not the integrator. |
| `convergenceStudy.m` | Final-state error falls as Δt⁴ (fitted order 4.12), so the integrator is implemented correctly and the step size is in the asymptotic range. |
| `drydenValidation.m` | Gust spectra and variances match the Dryden specification. |
| `tests/test_uavsim.m` | 12 tests. Each compares the code with something independent of it. |

## 4. Reference values (25 m/s cruise)

- Trim: α = 2.85°, δe = −7.1°, throttle 0.77, L/D = 10.4
- Short period: ωn = 11.0 rad/s, ζ = 0.44
- Phugoid: period 13.1 s, ζ = 0.29
- Roll subsidence: time constant 0.045 s
- Dutch roll: ωn = 4.8 rad/s, ζ = 0.24
- Spiral: unstable, doubles in 7.8 s (the Aerosonde data has Clβ·Cnr < Cnβ·Clr)
- Highest level speed at full throttle: 32 m/s

`results/summary.txt` lists the full set, including the Monte Carlo statistics.

## 5. Known simplifications

- Constant air density (fine for the 100–130 m altitude band flown here)
- Flat, non-rotating Earth
- Rigid airframe
- No actuator dynamics, sensor noise or delays
- Lateral aerodynamics linear in β and the rates (accurate at these small angles)
- Turbulence filters built at the 25 m/s design speed and not updated as speed changes
- The autopilot holds heading, not ground course, so a steady crosswind causes drift (`opts.windNED` exists to study this)

## References

1. R. W. Beard, T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University Press, 2012, and the authors' mavsim supplement (aircraft data).
2. B. L. Stevens, F. L. Lewis, E. N. Johnson, *Aircraft Control and Simulation*, 3rd ed., Wiley, 2016.
3. R. C. Nelson, *Flight Stability and Automatic Control*, 2nd ed., McGraw-Hill, 1998 (mode approximations).
4. A. J. Laub, "A Schur method for solving algebraic Riccati equations," *IEEE Trans. Automatic Control*, 24(6), 1979.
5. C. F. Van Loan, "Computing integrals involving the matrix exponential," *IEEE Trans. Automatic Control*, 23(3), 1978.
6. MIL-F-8785C, *Flying Qualities of Piloted Airplanes*, 1980 (Dryden turbulence model).
7. A. E. Bryson, Y.-C. Ho, *Applied Optimal Control*, Hemisphere, 1975 (Bryson's rule).
