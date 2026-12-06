function S = poleSweep(P, VaGrid)
%POLESWEEP Eigenvalues and mode data of the linearised aircraft across speed.
%   S = uav.poleSweep(P, VaGrid) trims and linearises at each airspeed
%   (straight and level) and returns:
%   S.Va, S.lamLon (4xN), S.lamLat (4xN), S.modes (struct array of uav.modes
%   tables, one per airspeed)

nV = numel(VaGrid);
S.Va = VaGrid(:).';
S.lamLon = zeros(4, nV);
S.lamLat = zeros(4, nV);
z0 = [];
for i = 1:nV
    [x12, d0, info] = uav.trim(VaGrid(i), 0, Inf, P, z0);
    z0  = info.z;
    lin = uav.linearize(x12, d0, P);
    md  = uav.modes(lin, info, P);
    S.lamLon(:, i) = md.lamLon;
    S.lamLat(:, i) = md.lamLat;
    S.modes(i).table = md.table;
end
end
