function [K, S, info] = lqrCare(A, B, Q, R)
%LQRCARE Continuous-time LQR gain without the Control System Toolbox.
%   [K, S, info] = uav.lqrCare(A, B, Q, R) minimises
%       J = integral( x'Qx + u'Ru ) dt   subject to  x_dot = Ax + Bu
%   and returns the gain K (u = -Kx), the Riccati solution S and
%   info.residual (norm of the Riccati equation, should be ~1e-10 or less),
%   info.clEig (closed-loop eigenvalues).
%
%   Method: the stable invariant subspace of the Hamiltonian matrix
%       H = [ A  -B R^-1 B' ;  -Q  -A' ]
%   is found with an ordered complex Schur decomposition (Laub, 1979).
%   If [U11; U21] spans it, S = U21 / U11.

n    = size(A, 1);
Rinv = R \ eye(size(R));
H    = [A, -B*Rinv*B.'; -Q, -A.'];

[U, T] = schur(H, 'complex');
stable = real(diag(T)) < 0;
if nnz(stable) ~= n
    error('uav:lqrCare:notStabilizable', ...
          'Hamiltonian has %d stable eigenvalues, expected %d. Check (A,B) stabilisable and (A,Q) detectable.', ...
          nnz(stable), n);
end
[U, ~] = ordschur(U, T, stable);
U11 = U(1:n, 1:n);
U21 = U(n+1:end, 1:n);

S = real(U21 / U11);
S = (S + S.') / 2;                       % remove round-off asymmetry
K = Rinv * B.' * S;

info.residual = norm(A.'*S + S*A - S*B*Rinv*B.'*S + Q, 'fro') / max(1, norm(Q, 'fro'));
info.clEig    = eig(A - B*K);
end
