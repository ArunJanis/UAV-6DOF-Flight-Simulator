function P = updateDerived(P)
%UPDATEDERIVED Recompute quantities that depend on the primary parameters.
%   P = uav.updateDerived(P) must be called after any change to mass,
%   inertia or geometry (for example inside a Monte Carlo loop), so the
%   inertia matrix, its inverse and the aspect ratio stay consistent.

P.J    = [P.Jx 0 -P.Jxz; 0 P.Jy 0; -P.Jxz 0 P.Jz];
P.Jinv = inv(P.J);
P.AR   = P.b^2 / P.S;
end
