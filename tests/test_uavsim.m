%TEST_UAVSIM Unit and validation tests for the UAV 6-DOF simulator.
%   MATLAB:  results = runtests('tests')     (each %% section is one test)
%   Octave:  run tests/test_uavsim.m         (sections run in order)
%
%   Every test checks the code against something independent of it:
%   an exact solution, a conservation law, a textbook approximation or a
%   second way of computing the same quantity.

P   = uav.aerosondeParams();
d2r = pi/180;

%% Quaternion, Euler angle and rotation matrix conversions agree
rng(1);
for k = 1:50
    a = [2*pi*rand - pi, (pi - 0.2)*rand - (pi/2 - 0.1), 2*pi*rand - pi];
    e = uav.euler2quat(a(1), a(2), a(3));
    [phi, theta, psi] = uav.quat2euler(e);
    assert(abs(norm(e) - 1) < 1e-14, 'quaternion not unit length');
    assert(max(abs(uav.wrapAngle([phi theta psi] - a))) < 1e-12, 'Euler round trip failed');
    cf = cos(a(1)); sf = sin(a(1)); ct = cos(a(2)); st = sin(a(2)); cp = cos(a(3)); sp = sin(a(3));
    Rz = [cp -sp 0; sp cp 0; 0 0 1];  Ry = [ct 0 st; 0 1 0; -st 0 ct];  Rx = [1 0 0; 0 cf -sf; 0 sf cf];
    R  = uav.quat2dcm(e);
    assert(norm(R - Rz*Ry*Rx) < 1e-12, 'DCM disagrees with 3-2-1 Euler rotation');
    assert(norm(R.'*R - eye(3)) < 1e-12 && abs(det(R) - 1) < 1e-12, 'DCM not a rotation');
end

%% Free fall matches the exact solution
% Only gravity acts, so position is quadratic in time and RK4 is exact.
x  = [0; 0; 0; 0; 0; 0; uav.euler2quat(0.2, -0.1, 0.7); 0; 0; 0];
dt = 0.01;  T = 3;
for k = 1:round(T/dt)
    f  = @(xx) uav.rigidBody(xx, uav.quat2dcm(xx(7:10)).' * [0; 0; P.m*P.g], [0; 0; 0], P);
    k1 = f(x); k2 = f(x + dt/2*k1); k3 = f(x + dt/2*k2); k4 = f(x + dt*k3);
    x  = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end
assert(abs(x(3) - 0.5*P.g*T^2) < 1e-9, 'free-fall distance wrong');
assert(norm(x(1:2)) < 1e-9, 'free fall drifted horizontally');

%% Torque-free tumbling conserves energy and angular momentum
x = [0; 0; 0; 0; 0; 0; 1; 0; 0; 0; 1.0; 0.5; -0.8];
energy  = @(x) 0.5 * x(11:13).' * P.J * x(11:13);
hInert  = @(x) uav.quat2dcm(x(7:10)) * P.J * x(11:13);     % momentum in inertial axes
E0 = energy(x);  H0 = hInert(x);
dt = 0.001;
for k = 1:5000
    f  = @(xx) uav.rigidBody(xx, [0; 0; 0], [0; 0; 0], P);
    k1 = f(x); k2 = f(x + dt/2*k1); k3 = f(x + dt/2*k2); k4 = f(x + dt*k3);
    x  = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    x(7:10) = x(7:10) / norm(x(7:10));
end
assert(abs(energy(x) - E0) / E0 < 1e-8, 'kinetic energy not conserved');
assert(norm(hInert(x) - H0) / norm(H0) < 1e-8, 'angular momentum not conserved');

%% Propeller operating point balances motor and propeller torque
for Va = [15 25 35]
    for dt = [0.3 0.6 1.0]
        [T, Q, Om] = uav.propulsion(Va, dt, P);
        Qmotor = P.KQ * ((P.Vmax*dt - P.KV*Om) / P.Rmotor - P.i0);
        assert(abs(Q - Qmotor) < 1e-9 * max(1, abs(Q)), 'torque balance violated');
    end
    T1 = uav.propulsion(Va, 0.5, P);  T2 = uav.propulsion(Va, 0.8, P);
    assert(T2 > T1, 'thrust must increase with throttle');
end

%% Straight-and-level trim satisfies the equations of motion
[x12, delta, info] = uav.trim(25, 0, Inf, P);
assert(info.converged && info.residual < 1e-10, 'trim did not converge');
f = uav.dynamicsEuler(x12, delta, P);
assert(norm(f(4:12)) < 1e-9, 'trim state is not an equilibrium');
assert(abs(info.lift / (P.m*P.g) - 1) < 0.01, 'lift does not balance weight');
assert(abs(info.thrust - info.drag) / info.drag < 0.02, 'thrust does not balance drag');
assert(info.feasible, 'cruise trim outside actuator limits');

%% Coordinated climbing turn trim is consistent
gam = 5*d2r;  Rt = 150;
[x12, delta, info] = uav.trim(25, gam, Rt, P);
f = uav.dynamicsEuler(x12, delta, P);
assert(info.converged, 'turn trim did not converge');
assert(abs(-f(3) - 25*sin(gam)) < 1e-9, 'climb rate wrong');
assert(abs(f(9) - 25*cos(gam)/Rt) < 1e-9, 'turn rate wrong');
assert(abs(info.beta) < 1e-9, 'turn is not coordinated');
assert(abs(info.loadFactor - cos(gam)/cos(info.phi)) < 0.03, 'load factor inconsistent with bank angle');

%% Linear model reproduces small nonlinear perturbations
[x12, delta] = uav.trim(25, 0, Inf, P);
lin = uav.linearize(x12, delta, P);
f0  = uav.dynamicsEuler(x12, delta, P);          % not zero: the aircraft is moving north
rng(2);
for k = 1:10
    dx = 1e-4 * randn(12, 1);
    du = 1e-4 * randn(4, 1);
    dfNL = uav.dynamicsEuler(x12 + dx, delta + du, P) - f0;
    dfL  = lin.A*dx + lin.B*du;
    assert(norm(dfNL - dfL) / norm(dfL) < 1e-3, 'Jacobian does not match the nonlinear model');
end

%% Longitudinal and lateral dynamics decouple in level flight
[x12, delta] = uav.trim(25, 0, Inf, P);
lin = uav.linearize(x12, delta, P);
assert(lin.coupling < 0.01, 'longitudinal/lateral coupling unexpectedly large');

%% Mode estimates agree with reduced-order approximations
[x12, delta, info] = uav.trim(25, 0, Inf, P);
md = uav.modes(uav.linearize(x12, delta, P), info, P);
rel = @(a, b) abs(a - b) / abs(b);
sp = md.table(1);  ph = md.table(2);  rl = md.table(3);  dr = md.table(4);  sl = md.table(5);
assert(rel(md.approx.shortPeriod.wn,   sp.wn)   < 0.02, 'short-period frequency');
assert(rel(md.approx.shortPeriod.zeta, sp.zeta) < 0.02, 'short-period damping');
assert(rel(md.approx.phugoid.wn,       ph.wn)   < 0.10, 'phugoid frequency');
assert(rel(md.approx.phugoid.zeta,     ph.zeta) < 0.10, 'phugoid damping');
assert(rel(md.approx.roll.lambda, real(rl.lambda)) < 0.02, 'roll subsidence');
assert(rel(md.approx.dutchRoll.wn,     dr.wn)   < 0.10, 'Dutch-roll frequency');
assert(md.approx.spiral.predictsStable == (real(sl.lambda) < 0), 'spiral stability sign');

%% Toolbox-free LQR solves the Riccati equation
rng(3);
for k = 1:5
    n = 6;  m = 2;
    A = randn(n);  B = randn(n, m);  Q = eye(n);  R = diag([1 2]);
    [K, S, linfo] = uav.lqrCare(A, B, Q, R);
    assert(linfo.residual < 1e-9, 'Riccati residual too large');
    assert(all(real(linfo.clEig) < 0), 'closed loop not stable');
    assert(norm(S - S.') < 1e-12 && min(eig(S)) > 0, 'Riccati solution not symmetric positive definite');
    if exist('lqr', 'file') == 2 && exist('care', 'file') == 2
        Kref = lqr(A, B, Q, R);
        assert(norm(K - Kref) / norm(Kref) < 1e-6, 'gain differs from Control System Toolbox lqr');
    end
end

%% Dryden filters produce the specified gust intensity exactly
for lvl = {'light', 'moderate'}
    for dtg = [0.01 0.05]
        D = uav.drydenValidation(25, dtg, lvl{1}, 60, 4);
        assert(max(abs(D.sigmaExact - D.sigma) ./ D.sigma) < 1e-6, ...
               'discrete turbulence model has the wrong variance');
    end
end

%% Autopilot flies the mission accurately in still air
TM  = uav.trimMap(P, 15:1:35, (-6:2:6)*d2r);
AP  = uav.designAutopilot(P, 25, TM);
out = uav.simulate(P, AP, uav.demoMission(), struct('turbulence', 'none'));
M   = uav.missionMetrics(out);
assert(~M.diverged, 'simulation diverged');
assert(M.hMax < 2,   'altitude tracking error above 2 m');
assert(M.psiMax < 2, 'heading tracking error above 2 deg');
assert(M.VaMax < 1,  'airspeed tracking error above 1 m/s');
assert(M.betaMax < 2, 'turns are not coordinated (sideslip above 2 deg)');
