function TM = trimMap(P, VaGrid, gammaGrid)
%TRIMMAP Trim the aircraft over a grid of airspeeds and flight-path angles.
%   TM = uav.trimMap(P, VaGrid, gammaGrid) solves uav.trim at every
%   (Va, gamma) pair, using the previous solution as the starting guess
%   (continuation), and returns matrices sized numel(gammaGrid) x numel(VaGrid):
%
%   TM.alpha, TM.theta, TM.de, TM.dt, TM.LD, TM.feasible, TM.residual
%
%   The autopilot interpolates TM.alpha, TM.de and TM.dt as feed-forward.

nV = numel(VaGrid); nG = numel(gammaGrid);
TM.Va = VaGrid(:).'; TM.gamma = gammaGrid(:);
[TM.alpha, TM.theta, TM.de, TM.dt, TM.LD, TM.residual] = deal(nan(nG, nV));
TM.feasible = false(nG, nV);

for i = 1:nG
    z0 = [];
    for j = 1:nV
        [~, d, info] = uav.trim(VaGrid(j), gammaGrid(i), Inf, P, z0);
        z0 = info.z;
        TM.alpha(i,j)    = info.alpha;
        TM.theta(i,j)    = info.theta;
        TM.de(i,j)       = d(1);
        TM.dt(i,j)       = d(4);
        TM.LD(i,j)       = info.LD;
        TM.residual(i,j) = info.residual;
        TM.feasible(i,j) = info.feasible;
    end
end
end
