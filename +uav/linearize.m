function lin = linearize(x12, delta, P)
%LINEARIZE Small-perturbation state-space models about a trim point.
%   lin = uav.linearize(x12, delta, P) returns the full 12-state Jacobians
%   A = df/dx and B = df/ddelta (central differences on the nonlinear
%   model) and the two classical sub-models:
%
%   Longitudinal  x = [u w q theta h]',   u = [de dt]'
%   Lateral       x = [v p r phi psi]',   u = [da dr]'
%
%   lin.coupling measures how much the two sets of states interact
%   (norm of the off-diagonal blocks relative to the diagonal ones). It is
%   close to zero for straight, wings-level trim, which justifies the split.

f = @(x) uav.dynamicsEuler(x, delta, P);
g = @(u) uav.dynamicsEuler(x12, u, P);
A = uav.numJacobian(f, x12);
B = uav.numJacobian(g, delta);

iLon = [4 6 11 8 3];                  % u w q theta pd
iLat = [5 10 12 7 9];                 % v p r phi psi
T    = diag([1 1 1 1 -1]);            % pd -> h = -pd

lin.A = A;  lin.B = B;
lin.Alon = T * A(iLon, iLon) * T;     lin.Blon = T * B(iLon, [1 4]);
lin.Alat = A(iLat, iLat);             lin.Blat = B(iLat, [2 3]);
lin.lonStates = {'u','w','q','theta','h'};   lin.lonInputs = {'de','dt'};
lin.latStates = {'v','p','r','phi','psi'};   lin.latInputs = {'da','dr'};
lin.coupling  = max(norm(A(iLon, iLat)) / norm(A(iLon, iLon)), ...
                    norm(A(iLat, iLon)) / norm(A(iLat, iLat)));
lin.x0 = x12;  lin.u0 = delta;
end
