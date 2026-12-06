function P = aerosondeParams()
%AEROSONDEPARAMS Physical, aerodynamic and propulsion data for an Aerosonde-class UAV.
%   P = uav.aerosondeParams() returns a struct holding every constant the
%   simulator needs. Values are those published with R. Beard & T. McLain,
%   "Small Unmanned Aircraft: Theory and Practice" (Princeton, 2012) and the
%   authors' public simulation supplement (github.com/byu-magicc/mavsim_public,
%   file parameters/aerosonde_parameters).
%
%   Units are SI throughout: m, kg, s, rad, N.
%
%   See also uav.updateDerived, uav.forcesMoments.

% ---------------------------------------------------------------- mass & geometry
P.m    = 11.0;        % mass                          [kg]
P.Jx   = 0.8244;      % roll inertia                  [kg m^2]
P.Jy   = 1.135;       % pitch inertia                 [kg m^2]
P.Jz   = 1.759;       % yaw inertia                   [kg m^2]
P.Jxz  = 0.1204;      % product of inertia            [kg m^2]
P.S    = 0.55;        % wing area                     [m^2]
P.b    = 2.8956;      % wing span                     [m]
P.c    = 0.18994;     % mean aerodynamic chord        [m]
P.rho  = 1.2682;      % air density                   [kg/m^3]
P.e    = 0.9;         % Oswald efficiency             [-]
P.g    = 9.81;        % gravity                       [m/s^2]

% ---------------------------------------------------------------- longitudinal
P.CL0     = 0.23;     P.CLalpha = 5.61;    P.CLq = 7.95;    P.CLde = 0.13;
P.CDp     = 0.043;    P.CDq     = 0.0;     P.CDde = 0.0135;
P.Cm0     = 0.0135;   P.Cmalpha = -2.74;   P.Cmq = -38.21;  P.Cmde = -0.99;
P.Mstall  = 50.0;     % stall blending transition rate [1/rad]
P.alpha0  = 0.47;     % stall angle used by the blending function [rad]

% ---------------------------------------------------------------- lateral-directional
P.CY0 = 0.0;   P.CYbeta = -0.98;  P.CYp = 0.0;    P.CYr = 0.0;    P.CYda = 0.075;  P.CYdr = 0.19;
P.Cl0 = 0.0;   P.Clbeta = -0.13;  P.Clp = -0.51;  P.Clr = 0.25;   P.Clda = 0.17;   P.Cldr = 0.0024;
P.Cn0 = 0.0;   P.Cnbeta = 0.073;  P.Cnp = 0.069;  P.Cnr = -0.095; P.Cnda = -0.011; P.Cndr = -0.069;

% ---------------------------------------------------------------- electric motor + propeller
P.Dprop  = 20 * 0.0254;           % propeller diameter            [m]
P.KV     = 60 / (2*pi*145);       % back-EMF constant (145 RPM/V) [V s/rad]
P.KQ     = P.KV;                  % torque constant               [N m/A]
P.Rmotor = 0.042;                 % winding resistance            [ohm]
P.i0     = 1.5;                   % no-load current               [A]
P.Vmax   = 3.7 * 12;              % 12-cell LiPo pack voltage     [V]
P.CQ2 = -0.01664;  P.CQ1 = 0.004970;  P.CQ0 = 0.005230;   % torque coeff. vs advance ratio
P.CT2 = -0.1079;   P.CT1 = -0.06044;  P.CT0 = 0.09357;    % thrust coeff. vs advance ratio

% ---------------------------------------------------------------- actuator limits
d2r = pi/180;
P.deLim = 30*d2r;    % elevator    [rad]
P.daLim = 30*d2r;    % aileron     [rad]
P.drLim = 30*d2r;    % rudder      [rad]
P.dtLim = [0 1];     % throttle    [-]

P = uav.updateDerived(P);
end
