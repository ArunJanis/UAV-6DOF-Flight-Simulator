function G = drydenModel(Va, dt, level)
%DRYDENMODEL Discrete-time Dryden turbulence filters (MIL-F-8785C form).
%   G = uav.drydenModel(Va, dt, level) builds shaping filters that turn
%   unit white noise into body-axis gusts [u_g v_g w_g] for airspeed Va
%   [m/s] and sample time dt [s]. level is 'none', 'light' or 'moderate'
%   (low-altitude values, as tabulated by Beard & McLain).
%
%       H_u(s) = sigma_u sqrt(2Va/L_u) / (s + Va/L_u)
%       H_v(s) = sigma_v sqrt(3Va/L_v) (s + Va/(sqrt(3)L_v)) / (s + Va/L_v)^2
%       H_w(s) = same form as H_v with sigma_w, L_w
%
%   Discretisation is exact for a white-noise input (Van Loan's method):
%       x[k+1] = Ad x[k] + w[k],  w ~ N(0, Qd),   gust = C x
%   so the gust variance is right for any dt, not only for small dt.
%
%   G fields: Ad, C, Lq (Cholesky factor of Qd), A, B (continuous), sigma, L

switch lower(level)
    case 'none',     sigma = [0 0 0];          Lscale = [200 200 50];
    case 'light',    sigma = [1.06 1.06 0.7];  Lscale = [200 200 50];
    case 'moderate', sigma = [2.12 2.12 1.4];  Lscale = [200 200 50];
    otherwise, error('uav:drydenModel:level', 'Unknown turbulence level "%s".', level);
end

% ---------------------------------------------------------------- continuous filters
au = Va / Lscale(1);
Au = -au;  Bu = 1;  Cu = sigma(1) * sqrt(2*au);

[Av, Bv, Cv] = secondOrder(Va / Lscale(2), sigma(2));
[Aw, Bw, Cw] = secondOrder(Va / Lscale(3), sigma(3));

A = blkdiag(Au, Av, Aw);
B = blkdiag(Bu, Bv, Bw);
C = blkdiag(Cu, Cv, Cw);

% ---------------------------------------------------------------- Van Loan discretisation
n  = size(A, 1);
M  = expm([-A, B*B.'; zeros(n), A.'] * dt);
Ad = M(n+1:end, n+1:end).';
Qd = Ad * M(1:n, n+1:end);
Qd = (Qd + Qd.') / 2;

G.A = A; G.B = B; G.C = C;
G.Ad = Ad; G.Qd = Qd;
G.Lq = chol(Qd + 1e-15*eye(n), 'lower');
G.sigma = sigma; G.L = Lscale; G.Va = Va; G.dt = dt; G.level = level;
G.n = n;
end

% =====================================================================
function [A, B, C] = secondOrder(a, sig)
% K (s + a/sqrt(3)) / (s + a)^2 in controllable canonical form
K = sig * sqrt(3*a);
A = [0 1; -a^2 -2*a];
B = [0; 1];
C = K * [a/sqrt(3), 1];
end
