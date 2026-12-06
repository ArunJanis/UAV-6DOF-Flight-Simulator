# UAV 6-DOF Flight Simulator with LQR Autopilot (MATLAB)

[![MATLAB tests](https://github.com/ArunJanis/UAV-6DOF-Flight-Simulator/actions/workflows/matlab-tests.yml/badge.svg)](https://github.com/ArunJanis/UAV-6DOF-Flight-Simulator/actions/workflows/matlab-tests.yml) ![MATLAB R2019b+](https://img.shields.io/badge/MATLAB-R2019b%2B-0076A8) ![Toolboxes](https://img.shields.io/badge/toolboxes-none%20required-2A9D8F) ![License: MIT](https://img.shields.io/badge/license-MIT-lightgrey)

A nonlinear six-degree-of-freedom simulation of a small fixed-wing UAV (Aerosonde class). It covers trim, linearisation and stability analysis, LQR autopilot design, Dryden turbulence and a 100-flight Monte Carlo robustness study. Written in base MATLAB with no toolboxes; also runs in GNU Octave.

![Flight path](results/07_flight_path_3d.png)

## Results

| What was checked | Against | Result |
|---|---|---|
| Trim solver, 147 operating points | Equations of motion | residual ≤ 8.9e-12 |
| Linear model, 8 response channels | Nonlinear 6-DOF doublet responses | NRMSE 0.3–3.5% |
| Short-period and roll modes | Reduced-order approximations | within 0.1% and 0.8% |
| Phugoid and Dutch-roll modes | 2-state approximations | within 5.9% and 5.5% |
| RK4 integrator | Theoretical order of accuracy (4) | measured 4.12 |
| Rigid-body equations | Exact free fall; energy and momentum conservation | errors < 1e-8 |
| Dryden turbulence | MIL-F-8785C intensities and spectra | variance exact to 1e-6 |
| Riccati solver | Riccati equation residual | 8.7e-13 and 2.0e-12 |
| Mission tracking, still air | Commands | altitude ±0.69 m, heading ±0.37° |
| Mission tracking, moderate turbulence | Commands | altitude ±2.11 m, heading ±2.55° |
| Monte Carlo, 100 flights, ±15% aero / ±10% mass error | Altitude 10 m, heading 15°, bank 45° | **100/100 passed**, 0 diverged |
| Test suite | `runAllTests` | 12/12 pass |

Full numbers are in [`results/summary.txt`](results/summary.txt).

## Quick start

```matlab
main            % full pipeline: writes 8 figures and summary.txt to results/
runAllTests     % 12 unit and validation tests
```

For a quicker first run, set `cfg.nMonteCarlo = 20;` before calling `main`. With the Parallel Computing Toolbox the Monte Carlo runs in parallel automatically; without it, `parfor` runs as a normal loop and gives identical results.

In Octave: `octave --eval "main"`.

Requirements: MATLAB R2019b or newer, or GNU Octave 8. No toolboxes.

## What the pipeline does

### 1. Nonlinear model
- 13-state rigid body with quaternion attitude (no gimbal lock)
- Lift curve blended into flat-plate lift past stall; parabolic drag polar
- Electric motor and propeller, solved from the motor/propeller torque balance in closed form
- Propeller reaction torque included, which is why straight flight needs 0.34° of aileron

### 2. Trim across the envelope
A damped Newton solver finds the controls and attitude for any airspeed, climb angle and coordinated turn radius. Sweeping 21 airspeeds × 7 climb angles maps the flight envelope: full elevator limits the low-speed end and full throttle limits the top level speed at 32 m/s.

![Trim map](results/01_trim_map.png)

### 3. Linearisation and dynamic modes
Central-difference Jacobians give the longitudinal and lateral state-space models. Cross-coupling at cruise is 0.006, which justifies designing the two channels separately. All five classical modes are identified and checked against textbook approximations.

| Mode at 25 m/s | ωn [rad/s] | ζ | Note |
|---|---|---|---|
| Short period | 11.0 | 0.44 | |
| Phugoid | 0.50 | 0.29 | Lanchester's estimate gives ζ = 0.07; thrust that falls with speed supplies the rest |
| Roll subsidence | 22.4 | (real) | time constant 0.045 s |
| Dutch roll | 4.8 | 0.24 | |
| Spiral | 0.089 | (real) | slowly divergent, doubles in 7.8 s, as the spiral criterion predicts |

![Pole map](results/02_pole_map.png)

### 4. Model verification
Elevator and aileron doublets applied to the nonlinear and the linear model agree to within 3.5% NRMSE. The integrator converges at 4th order. Sixty minutes of simulated gusts reproduce the Dryden spectra.

![Linear vs nonlinear](results/03_linear_vs_nonlinear.png)
![Numerical verification](results/04_numerical_verification.png)
![Dryden spectra](results/05_dryden_spectra.png)

### 5. Autopilot
LQR with integral action on altitude, airspeed and heading, with weights from Bryson's rule. The Riccati equation is solved by the Hamiltonian Schur method, written from scratch.

The autopilot also has:
- feed-forward from the trim map
- a reference model that limits climb rate, turn rate and bank angle to what the airframe can fly
- coordinated-turn reference rates
- conditional-integration anti-windup

![Mission response](results/06_mission_response.png)

### 6. Monte Carlo robustness
Each of the 100 flights scales 14 aerodynamic derivatives by random factors within ±15% and mass and inertias within ±10%, with fresh turbulence every time. The autopilot gains stay those designed on the nominal model.

All 100 flights passed:

| Metric | Mean | 95th percentile | Worst | Limit |
|---|---|---|---|---|
| Max altitude error [m] | 1.88 | 2.66 | 3.32 | 10 |
| Max heading error [deg] | 2.20 | 2.80 | 3.16 | 15 |
| Max bank angle [deg] | 34.0 | 37.4 | 40.8 | 45 |

![Monte Carlo](results/08_monte_carlo.png)

## Project structure

```
main.m                  full pipeline
runAllTests.m           test runner (MATLAB runtests or Octave)
+uav/                   model, analysis, control and simulation
  aerosondeParams.m       aircraft data
  forcesMoments.m         aerodynamics, gravity, propulsion
  propulsion.m            motor + propeller operating point
  rigidBody.m             6-DOF equations, quaternion kinematics
  dynamics.m              f(x, u, wind) for simulation
  dynamicsEuler.m         12-state form for trim and linearisation
  trim.m, trimMap.m       steady flight solutions
  newtonSolve.m           damped Newton / Levenberg-Marquardt
  linearize.m, modes.m    state-space models and modal analysis
  lqrCare.m               Riccati solver (Hamiltonian Schur method)
  designAutopilot.m       LQI gain design
  referenceGenerator.m    flyable reference trajectories
  autopilot.m             control law with feed-forward and anti-windup
  drydenModel.m           turbulence filters, exact discretisation
  simulate.m              closed-loop RK4 simulation
  missionMetrics.m        tracking metrics and pass/fail
  monteCarlo.m            robustness study (parfor)
  ...                     validation helpers
+viz/                   plotting, one function per figure
tests/test_uavsim.m     12 script-based tests
docs/TECHNICAL_NOTES.md design notes, file by file, and limitations
```

## Conventions

| Item | Convention |
|---|---|
| Frames | NED inertial; body axes x forward, y right, z down |
| Simulation state | `[pn pe pd u v w e0 ex ey ez p q r]'` |
| Analysis state | `[pn pe pd u v w phi theta psi p q r]'` |
| Controls | `[de da dr dt]'` |
| Units | SI and radians throughout |

## Limitations

The model assumes:
- constant air density and a flat Earth
- a rigid airframe
- no actuator dynamics, sensor noise or delays

The autopilot holds heading, not ground course. [`docs/TECHNICAL_NOTES.md`](docs/TECHNICAL_NOTES.md) covers the design in detail and lists these assumptions.

## References

- R. W. Beard, T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton, 2012 (aircraft data via the authors' mavsim supplement)
- B. L. Stevens, F. L. Lewis, E. N. Johnson, *Aircraft Control and Simulation*, 3rd ed., Wiley, 2016
- R. C. Nelson, *Flight Stability and Automatic Control*, 2nd ed., McGraw-Hill, 1998
- A. J. Laub, "A Schur method for solving algebraic Riccati equations," *IEEE TAC* 24(6), 1979
- C. F. Van Loan, "Computing integrals involving the matrix exponential," *IEEE TAC* 23(3), 1978
- MIL-F-8785C, *Flying Qualities of Piloted Airplanes*, 1980

## Author

**Arun Janakiraman**, Aerospace Engineering, Amity University · [ORCID 0009-0000-1607-2373](https://orcid.org/0009-0000-1607-2373) · arun.janis.career@gmail.com

Available for MATLAB, CFD (ANSYS Fluent), FEA and CAD work on [Upwork](https://www.upwork.com/freelancers/~0173aa612c6f0eb319).

MIT License.
