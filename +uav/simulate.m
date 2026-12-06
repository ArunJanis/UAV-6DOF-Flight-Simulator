function out = simulate(P, AP, mission, opts)
%SIMULATE Closed-loop 6-DOF flight with the LQI autopilot and Dryden turbulence.
%   out = uav.simulate(P, AP, mission)
%   out = uav.simulate(P, AP, mission, opts)
%
%   P        plant parameters. May differ from the ones AP was designed
%            with; that is how robustness is tested (uav.monteCarlo).
%   AP       autopilot from uav.designAutopilot
%   mission  struct of piecewise-constant commands, all vectors of equal
%            length: t [s], h [m], Va [m/s], psi [rad]
%   opts     optional struct:
%            dt          integration and control step   (default 0.01 s)
%            Tf          final time                     (default mission.t(end) + 15 s)
%            turbulence  'none' | 'light' | 'moderate'  (default 'moderate')
%            seed        random seed for the turbulence (default 1)
%            windNED     steady wind, 3x1 [m/s]         (default zeros)
%
%   The aircraft starts trimmed for its own (possibly perturbed) model at
%   the first commanded airspeed. States are integrated with fixed-step
%   RK4; the autopilot and turbulence update once per step (zero-order hold),
%   as they would on a flight computer. The quaternion is renormalised after
%   every step. The run stops early if the aircraft diverges.
%
%   out: t, pos (3xN), Va, alpha, beta, phi, theta, psi, pqr (3xN),
%        delta (4xN), ref (struct: h Va psi phi), gust (3xN), saturated,
%        diverged, opts
%
%   See also uav.missionMetrics, uav.monteCarlo.

if nargin < 4, opts = struct(); end
opts = setDefault(opts, 'dt', 0.01);
opts = setDefault(opts, 'Tf', mission.t(end) + 15);
opts = setDefault(opts, 'turbulence', 'moderate');
opts = setDefault(opts, 'seed', 1);
opts = setDefault(opts, 'windNED', zeros(3,1));

dt   = opts.dt;
N    = round(opts.Tf / dt) + 1;
wind = opts.windNED(:);
G    = uav.drydenModel(AP.Va0, dt, opts.turbulence);
rng(opts.seed);

% ---------------------------------------------------------------- initial condition
[x12, ~] = uav.trim(mission.Va(1), 0, Inf, P);
x = [0; 0; -mission.h(1); x12(4:6); ...
     uav.euler2quat(x12(7), x12(8), mission.psi(1)); x12(10:12)];
ref = struct('h', mission.h(1), 'hdot', 0, 'Va', mission.Va(1), ...
             'psi', mission.psi(1), 'psidot', 0);
z  = zeros(3, 1);
xg = zeros(G.n, 1);

% ---------------------------------------------------------------- log buffers
L.t = (0:N-1) * dt;
[L.pos, L.pqr, L.gust] = deal(nan(3, N));
L.delta = nan(4, N);
[L.Va, L.alpha, L.beta, L.phi, L.theta, L.psi, L.saturated] = deal(nan(1, N));
[L.ref.h, L.ref.Va, L.ref.psi, L.ref.phi] = deal(nan(1, N));
diverged = false;

% ---------------------------------------------------------------- main loop
for k = 1:N
    t = L.t(k);
    i = find(mission.t <= t + 1e-9, 1, 'last');
    if k > 1
        cmd = struct('h', mission.h(i), 'Va', mission.Va(i), 'psi', mission.psi(i));
        ref = uav.referenceGenerator(ref, cmd, AP, dt);
    end

    gust = G.C * xg;
    R    = uav.quat2dcm(x(7:10));
    Vrel = x(4:6) - (R.' * wind + gust);
    Va   = norm(Vrel);

    [delta, zdot, ff] = uav.autopilot(x, Va, ref, z, AP, P);

    % log
    [phi, theta, psi] = uav.quat2euler(x(7:10));
    L.pos(:, k) = x(1:3);   L.pqr(:, k) = x(11:13);  L.gust(:, k) = gust;
    L.delta(:, k) = delta;
    L.Va(k) = Va;  L.alpha(k) = atan2(Vrel(3), Vrel(1));  L.beta(k) = asin(Vrel(2)/Va);
    L.phi(k) = phi;  L.theta(k) = theta;  L.psi(k) = psi;
    L.saturated(k) = ff.saturated;
    L.ref.h(k) = ref.h;  L.ref.Va(k) = ref.Va;  L.ref.psi(k) = ref.psi;  L.ref.phi(k) = ff.phiRef;

    if k == N, break; end

    % RK4 step (controls and gust held over the step)
    k1 = uav.dynamics(x,              delta, wind, gust, P);
    k2 = uav.dynamics(x + 0.5*dt*k1,  delta, wind, gust, P);
    k3 = uav.dynamics(x + 0.5*dt*k2,  delta, wind, gust, P);
    k4 = uav.dynamics(x + dt*k3,      delta, wind, gust, P);
    x  = x + dt/6 * (k1 + 2*k2 + 2*k3 + k4);
    x(7:10) = x(7:10) / norm(x(7:10));

    z  = z + zdot * dt;
    xg = G.Ad * xg + G.Lq * randn(G.n, 1);

    if any(~isfinite(x)) || Va > 80 || Va < 5 || -x(3) < 0
        diverged = true;
        break
    end
end

out = L;
out.diverged = diverged;
out.opts = opts;
end

% =====================================================================
function s = setDefault(s, name, value)
if ~isfield(s, name) || isempty(s.(name))
    s.(name) = value;
end
end
