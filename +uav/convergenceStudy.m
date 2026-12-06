function C = convergenceStudy(P, Tf, dts)
%CONVERGENCESTUDY Verify that the RK4 integrator converges at fourth order.
%   C = uav.convergenceStudy(P, Tf, dts) starts from straight-and-level trim
%   at 25 m/s with a roll and pitch rate disturbance, flies open loop for
%   Tf seconds with each step size in dts, and compares the final state
%   with a reference run at dts(end)/8. Inputs are smooth, so the error
%   should fall as dt^4; C.order is the fitted slope on a log-log plot.
%
%   C.dt, C.err (inf-norm of final-state error), C.order

[x12, d0] = uav.trim(25, 0, Inf, P);
x0 = [x12(1:6); uav.euler2quat(x12(7), x12(8), x12(9)); x12(10:12)];
x0(11) = 0.3;  x0(12) = 0.1;                    % 17 deg/s roll, 6 deg/s pitch rate
u  = @(t) d0;

dtRef = dts(end) / 8;
[~, Xr] = uav.simulateOpenLoop(P, x0, u, Tf, dtRef);
xRef = Xr(:, end);

C.dt  = dts(:).';
C.err = zeros(size(C.dt));
for i = 1:numel(dts)
    [~, X] = uav.simulateOpenLoop(P, x0, u, Tf, dts(i));
    C.err(i) = max(abs(X(:, end) - xRef));
end
c = polyfit(log(C.dt), log(C.err), 1);
C.order = c(1);
end
