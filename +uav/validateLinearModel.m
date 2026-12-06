function V = validateLinearModel(P, Va, Tf, dt)
%VALIDATELINEARMODEL Compare linear and nonlinear responses to control doublets.
%   V = uav.validateLinearModel(P, Va, Tf, dt) trims at airspeed Va, then
%   applies a 3 deg elevator doublet (t = 1-3 s) and a 4 deg aileron
%   doublet (t = 1-2 s) to both the nonlinear 6-DOF model and the 12-state
%   linear model from uav.linearize. The linear model is discretised
%   exactly (zero-order hold), so any mismatch comes from the
%   linearisation, not from the integrator.
%
%   V.t, V.nl (12xN nonlinear deviations), V.lin (12xN linear deviations),
%   V.channels (names and state indices compared), V.nrmse (fit error of
%   each channel, normalised by its peak-to-peak range)

d2r = pi/180;
[x12, d0] = uav.trim(Va, 0, Inf, P);
lin = uav.linearize(x12, d0, P);

dd = @(t) [3*d2r*((t >= 1 && t < 2) - (t >= 2 && t < 3));
           4*d2r*((t >= 1 && t < 1.5) - (t >= 1.5 && t < 2));
           0; 0];

% nonlinear
x13 = [x12(1:6); uav.euler2quat(x12(7), x12(8), x12(9)); x12(10:12)];
[t, X] = uav.simulateOpenLoop(P, x13, @(t) d0 + dd(t), Tf, dt);
[phi, theta, psi] = uav.quat2euler(X(7:10, :));
nl = [X(1:6, :); phi; theta; psi; X(11:13, :)] - x12;

% linear, exact ZOH discretisation
n  = 12;  m = 4;
Md = expm([lin.A lin.B; zeros(m, n+m)] * dt);
Ad = Md(1:n, 1:n);  Bd = Md(1:n, n+1:end);
xl = zeros(n, numel(t));
for k = 1:numel(t) - 1
    xl(:, k+1) = Ad * xl(:, k) + Bd * dd(t(k));
end

% compare in the variables an engineer looks at
chan = {'u [m/s]', 4; 'w [m/s]', 6; 'q [deg/s]', 11; 'theta [deg]', 8; ...
        'v [m/s]', 5; 'p [deg/s]', 10; 'r [deg/s]', 12; 'phi [deg]', 7};
V.nrmse = zeros(size(chan, 1), 1);
for i = 1:size(chan, 1)
    k = chan{i, 2};
    V.nrmse(i) = sqrt(mean((nl(k, :) - xl(k, :)).^2)) / (max(nl(k, :)) - min(nl(k, :)));
end
V.t = t;  V.nl = nl;  V.lin = xl;  V.channels = chan;
V.input = cell2mat(arrayfun(dd, t, 'UniformOutput', false));
V.x12 = x12;  V.d0 = d0;
end
