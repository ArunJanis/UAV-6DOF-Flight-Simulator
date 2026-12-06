function J = numJacobian(fun, x)
%NUMJACOBIAN Central-difference Jacobian of a vector function.
%   J = uav.numJacobian(fun, x) returns dfun/dx evaluated at x, where fun
%   maps an n-vector to an m-vector. The step for each variable scales with
%   its magnitude, which keeps truncation and round-off error balanced
%   (error is O(h^2)).

x  = x(:);
n  = numel(x);
f0 = fun(x);
J  = zeros(numel(f0), n);
for i = 1:n
    h  = 1e-6 * max(1, abs(x(i)));
    dx = zeros(n, 1);
    dx(i) = h;
    J(:, i) = (fun(x + dx) - fun(x - dx)) / (2*h);
end
end
