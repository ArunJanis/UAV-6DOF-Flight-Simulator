function [x12, delta, info] = trim(Va, gamma, Rturn, P, z0)
%TRIM Steady-state flight condition for given airspeed, climb angle and turn radius.
%   [x12, delta, info] = uav.trim(Va, gamma, Rturn, P) solves for the state
%   and controls that hold airspeed Va [m/s], flight-path angle gamma [rad]
%   and a coordinated turn of radius Rturn [m] (Inf for straight flight,
%   positive for a right turn). Optional z0 is an initial guess for
%   [alpha phi theta de da dr dt]'.
%
%   Unknowns (7):   alpha, phi, theta, de, da, dr, dt     (beta = 0)
%   Equations (7):  h_dot = Va sin(gamma), u_dot = v_dot = w_dot = 0,
%                   p_dot = q_dot = r_dot = 0
%   The body rates are set by the turn rate, so phi_dot = theta_dot = 0 and
%   psi_dot = Va cos(gamma)/R hold by construction.
%
%   info has the solver result plus aerodynamic quantities at trim and a
%   'feasible' flag (controls inside limits, angle of attack below stall).

if nargin < 3 || isempty(Rturn), Rturn = Inf; end
psiDot = Va*cos(gamma) / Rturn;
h0 = 100;
if nargin < 5 || isempty(z0)
    phi0 = atan(Va*psiDot / P.g);
    z0 = [0.05; phi0; 0.05 + gamma; -0.05; 0; 0; 0.5];
end

res = @(z) trimResidual(z, Va, gamma, psiDot, h0, P);
[z, sol] = uav.newtonSolve(res, z0);
[x12, delta] = buildState(z, Va, psiDot, h0);

% ---------------------------------------------------------------- report
x13 = [x12(1:6); uav.euler2quat(x12(7), x12(8), x12(9)); x12(10:12)];
[F, ~, air] = uav.forcesMoments(x13, delta, zeros(3,1), zeros(3,1), P);
T  = uav.propulsion(Va, delta(4), P);
e  = x13(7:10);
fg = P.m*P.g*[2*(e(2)*e(4) - e(3)*e(1)); 2*(e(3)*e(4) + e(2)*e(1)); e(4)^2+e(1)^2-e(2)^2-e(3)^2];
Fa = F - fg - [T; 0; 0];                       % aerodynamic force only
a  = air(2);
L  = Fa(1)*sin(a) - Fa(3)*cos(a);
D  = -Fa(1)*cos(a) - Fa(3)*sin(a);

info.converged  = sol.converged;
info.iterations = sol.iterations;
info.residual   = sol.residual;
info.z          = z;
info.Va = Va; info.gamma = gamma; info.R = Rturn;
info.alpha = air(2); info.beta = air(3);
info.phi = x12(7); info.theta = x12(8);
info.thrust = T; info.lift = L; info.drag = D; info.LD = L/D;
info.CL = L / (0.5*P.rho*Va^2*P.S);
info.loadFactor = L / (P.m*P.g);
info.feasible = sol.converged ...
    && abs(delta(1)) <= P.deLim && abs(delta(2)) <= P.daLim ...
    && abs(delta(3)) <= P.drLim && delta(4) >= P.dtLim(1) && delta(4) <= P.dtLim(2) ...
    && info.alpha < P.alpha0;
end

% =====================================================================
function r = trimResidual(z, Va, gamma, psiDot, h0, P)
[x12, delta] = buildState(z, Va, psiDot, h0);
f = uav.dynamicsEuler(x12, delta, P);
r = [-f(3) - Va*sin(gamma);     % climb rate
      f(4:6);                   % body accelerations
      f(10:12)];                % angular accelerations
end

function [x12, delta] = buildState(z, Va, psiDot, h0)
alpha = z(1); phi = z(2); theta = z(3);
u = Va*cos(alpha); v = 0; w = Va*sin(alpha);           % beta = 0
p = -psiDot*sin(theta);
q =  psiDot*sin(phi)*cos(theta);
r =  psiDot*cos(phi)*cos(theta);
x12   = [0; 0; -h0; u; v; w; phi; theta; 0; p; q; r];
delta = z(4:7);
end
