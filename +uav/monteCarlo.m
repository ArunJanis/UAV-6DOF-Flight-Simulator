function MC = monteCarlo(Pnom, AP, mission, N, opts)
%MONTECARLO Robustness of the autopilot to model error and turbulence.
%   MC = uav.monteCarlo(Pnom, AP, mission, N) flies the mission N times.
%   In each run every uncertain parameter is scaled by an independent
%   uniform factor and the turbulence uses a different random seed. The
%   autopilot gains stay those designed on the nominal model, so this tests
%   how much model error the design tolerates.
%
%   opts (optional struct):
%     spreadAero     +/- fraction on aerodynamic derivatives (default 0.15)
%     spreadMass     +/- fraction on mass and inertias       (default 0.10)
%     turbulence     Dryden level                            (default 'moderate')
%     seed           master seed                             (default 2026)
%     runIdx         subset of runs to execute               (default 1:N)
%     dtLog          sample time of stored histories [s]     (default 0.1)
%
%   All random draws are made up front from the master seed, so any run
%   can be repeated exactly on its own, and parfor gives the same answer as
%   a plain loop. With the Parallel Computing Toolbox the runs execute in
%   parallel; without it parfor runs as an ordinary for loop.
%
%   MC fields: factors (N x nPar), parNames, t, h, Va, psi, phi, ref
%   (histories on a common time grid, N x nT, NaN after divergence),
%   metrics (N x 1 struct array), passRate, table (summary statistics)

if nargin < 5, opts = struct(); end
opts = setDefault(opts, 'spreadAero', 0.15);
opts = setDefault(opts, 'spreadMass', 0.10);
opts = setDefault(opts, 'turbulence', 'moderate');
opts = setDefault(opts, 'seed', 2026);
opts = setDefault(opts, 'runIdx', 1:N);
opts = setDefault(opts, 'dtLog', 0.1);

aeroNames = {'CLalpha','CDp','Cmalpha','Cmq','Cmde','CYbeta','Clbeta','Clp', ...
             'Clr','Clda','Cnbeta','Cnr','Cndr','Cnda'};
massNames = {'m','Jx','Jy','Jz','Jxz'};
parNames  = [aeroNames, massNames];
spread    = [opts.spreadAero*ones(1, numel(aeroNames)), opts.spreadMass*ones(1, numel(massNames))];

rng(opts.seed);
factors = 1 + spread .* (2*rand(N, numel(parNames)) - 1);
seeds   = randi(2^31 - 1, N, 1);

simOpts = struct('turbulence', opts.turbulence);
Tf      = mission.t(end) + 15;
tGrid   = 0:opts.dtLog:Tf;
nT      = numel(tGrid);
[H, V, PSI, PHI] = deal(nan(N, nT));
metricMat = nan(N, 13);
idx = opts.runIdx(:).';
Hc  = cell(1, numel(idx));
Mc  = cell(1, numel(idx));

parfor ii = 1:numel(idx)
    i  = idx(ii);
    Pi = Pnom;
    for j = 1:numel(parNames)
        Pi.(parNames{j}) = Pnom.(parNames{j}) * factors(i, j);
    end
    Pi = uav.updateDerived(Pi);

    o = simOpts;  o.seed = seeds(i);
    out = uav.simulate(Pi, AP, mission, o);
    m   = uav.missionMetrics(out);

    ok = isfinite(out.Va);
    hRow   = interp1(out.t(ok), -out.pos(3, ok), tGrid);
    vRow   = interp1(out.t(ok), out.Va(ok),     tGrid);
    psiRow = interp1(out.t(ok), unwrap(out.psi(ok)), tGrid);
    phiRow = interp1(out.t(ok), out.phi(ok),    tGrid);
    Hc{ii} = {hRow, vRow, psiRow, phiRow};
    Mc{ii} = [m.hRMS m.hMax m.VaRMS m.VaMax m.psiRMS m.psiMax m.betaRMS ...
              m.betaMax m.phiMax m.satFrac m.diverged m.pass i];
end

for ii = 1:numel(idx)
    i = idx(ii);
    H(i,:) = Hc{ii}{1};  V(i,:) = Hc{ii}{2};  PSI(i,:) = Hc{ii}{3};  PHI(i,:) = Hc{ii}{4};
    metricMat(i,:) = Mc{ii};
end

% nominal reference on the same grid (no turbulence, nominal plant)
nomOut = uav.simulate(Pnom, AP, mission, struct('turbulence', 'none'));

MC.parNames = parNames;
MC.factors  = factors;
MC.seeds    = seeds;
MC.t   = tGrid;
MC.h   = H;   MC.Va = V;   MC.psi = PSI;   MC.phi = PHI;
MC.ref.h   = interp1(nomOut.t, nomOut.ref.h,   tGrid);
MC.ref.Va  = interp1(nomOut.t, nomOut.ref.Va,  tGrid);
MC.ref.psi = interp1(nomOut.t, unwrap(nomOut.ref.psi), tGrid);
MC.metricNames = {'hRMS','hMax','VaRMS','VaMax','psiRMS','psiMax','betaRMS', ...
                  'betaMax','phiMax','satFrac','diverged','pass','run'};
MC.metricMat = metricMat;
MC.opts = opts;
MC = uav.mcSummarise(MC);
end

% =====================================================================
function s = setDefault(s, name, value)
if ~isfield(s, name) || isempty(s.(name))
    s.(name) = value;
end
end
