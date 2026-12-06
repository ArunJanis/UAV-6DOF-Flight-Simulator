%MAIN Run the complete UAV 6-DOF analysis and regenerate every figure.
%   Steps: trim map -> linearisation and modes -> model verification ->
%   autopilot design -> mission simulation -> Monte Carlo -> summary.
%   Figures are written to results/*.png and the numbers to
%   results/summary.txt.
%
%   Optional settings: create a struct named cfg before running, e.g.
%       cfg.nMonteCarlo = 20;  main
%   Fields (defaults): nMonteCarlo (100), showFigures (true),
%   reuseMonteCarlo (false: load results/montecarlo.mat if it exists),
%   turbulence ('moderate').
%
%   Runs on base MATLAB R2019b or newer, and on GNU Octave 8. No toolboxes.

if ~exist('cfg', 'var'), cfg = struct(); end
defaults = struct('nMonteCarlo', 100, 'showFigures', true, ...
                  'reuseMonteCarlo', false, 'turbulence', 'moderate');
fn = fieldnames(defaults);
for k = 1:numel(fn)
    if ~isfield(cfg, fn{k}), cfg.(fn{k}) = defaults.(fn{k}); end
end

root   = fileparts(mfilename('fullpath'));
outDir = fullfile(root, 'results');
addpath(root);
if ~exist(outDir, 'dir'), mkdir(outDir); end
if cfg.showFigures, setappdata(0, 'uavVizVisible', 'on'); else, setappdata(0, 'uavVizVisible', 'off'); end

fid = fopen(fullfile(outDir, 'summary.txt'), 'w');
report = @(varargin) uav.tee(fid, varargin{:});   % print to screen and summary.txt
d2r = pi/180;  r2d = 180/pi;
T0  = tic;
P   = uav.aerosondeParams();
report('UAV 6-DOF FLIGHT SIMULATOR: RESULTS SUMMARY\n');
report('Aircraft: Aerosonde-class UAV, m = %.1f kg, b = %.2f m, S = %.2f m^2\n\n', P.m, P.b, P.S);

%% 1. Trim across the flight envelope
t1 = tic;
TM = uav.trimMap(P, 15:1:35, (-6:2:6)*d2r);
[x12, d0, trim0] = uav.trim(25, 0, Inf, P);
[~, dTurn, trimTurn] = uav.trim(25, 5*d2r, 150, P);
report('1. TRIM\n');
report('   %d trim points solved, %d flyable, largest residual %.1e (%.1f s)\n', ...
    numel(TM.dt), nnz(TM.feasible), max(TM.residual(:)), toc(t1));
report('   Cruise 25 m/s level : alpha %.2f deg, elevator %.2f deg, throttle %.3f, L/D %.2f\n', ...
    trim0.alpha*r2d, d0(1)*r2d, d0(4), trim0.LD);
report('   Climbing turn (gamma 5 deg, R 150 m): bank %.1f deg, alpha %.2f deg, throttle %.3f, n = %.3f\n', ...
    trimTurn.phi*r2d, trimTurn.alpha*r2d, dTurn(4), trimTurn.loadFactor);
VmaxLevel = max(TM.Va(TM.feasible(TM.gamma == 0, :)));
report('   Highest level-flight speed on full throttle: %d m/s\n\n', VmaxLevel);
viz.saveFigure(viz.trimMapPlot(TM), outDir, '01_trim_map');

%% 2. Linearisation and dynamic modes
lin = uav.linearize(x12, d0, P);
md  = uav.modes(lin, trim0, P);
S   = uav.poleSweep(P, 15:1:34);
report('2. DYNAMIC MODES at 25 m/s (longitudinal/lateral coupling %.1e)\n', lin.coupling);
report('   %-18s %10s %8s %10s %12s\n', 'Mode', 'wn [rad/s]', 'zeta', 'period [s]', 't_half [s]');
for k = 1:numel(md.table)
    s = md.table(k);
    report('   %-18s %10.3f %8.3f %10.2f %12.2f\n', s.name, s.wn, s.zeta, s.period, s.tHalf);
end
a = md.approx;
pct = @(x, y) 100*abs(x - y)/abs(y);
report('   Check against reduced-order approximations:\n');
report('     short period  wn %.3f vs %.3f (%.1f%%), zeta %.3f vs %.3f (%.1f%%)\n', ...
    a.shortPeriod.wn, md.table(1).wn, pct(a.shortPeriod.wn, md.table(1).wn), ...
    a.shortPeriod.zeta, md.table(1).zeta, pct(a.shortPeriod.zeta, md.table(1).zeta));
report('     phugoid       wn %.3f vs %.3f (%.1f%%), zeta %.3f vs %.3f (%.1f%%)\n', ...
    a.phugoid.wn, md.table(2).wn, pct(a.phugoid.wn, md.table(2).wn), ...
    a.phugoid.zeta, md.table(2).zeta, pct(a.phugoid.zeta, md.table(2).zeta));
report('     (Lanchester constant-thrust estimate: wn %.3f, zeta %.3f: thrust that falls with speed adds damping)\n', ...
    a.lanchester.wn, a.lanchester.zeta);
report('     roll          lambda %.2f vs %.2f (%.1f%%)\n', a.roll.lambda, real(md.table(3).lambda), ...
    pct(a.roll.lambda, real(md.table(3).lambda)));
report('     Dutch roll    wn %.3f vs %.3f (%.1f%%)\n', a.dutchRoll.wn, md.table(4).wn, ...
    pct(a.dutchRoll.wn, md.table(4).wn));
verdict = {'unstable', 'stable'};
report('     spiral        criterion %.4f predicts %s, eigenvalue %+.4f\n\n', a.spiral.criterion, ...
    verdict{a.spiral.predictsStable + 1}, real(md.table(5).lambda));
viz.saveFigure(viz.poleMapPlot(S, 25), outDir, '02_pole_map');

%% 3. Model verification
t3 = tic;
V  = uav.validateLinearModel(P, 25, 12, 0.01);
C4 = uav.convergenceStudy(P, 5, [0.04 0.02 0.01 0.005]);
D  = uav.drydenValidation(25, 0.01, 'moderate', 3600, 7);
report('3. VERIFICATION (%.1f s)\n', toc(t3));
report('   Linear vs nonlinear doublet responses, NRMSE: ');
cells = [V.channels(:, 1).'; num2cell(100*V.nrmse.')];
report('%s %.1f%%  ', cells{:});
report('\n   RK4 observed order of accuracy: %.2f (theory 4)\n', C4.order);
report('   Dryden gust sigma [m/s]  spec %s | discrete model %s | sampled 60 min %s\n\n', ...
    mat2str(D.sigma, 3), mat2str(D.sigmaExact, 4), mat2str(D.sigmaSim, 3));
viz.saveFigure(viz.validationPlot(V), outDir, '03_linear_vs_nonlinear');
viz.saveFigure(viz.convergencePlot(C4, D), outDir, '04_numerical_verification');
viz.saveFigure(viz.drydenPlot(D), outDir, '05_dryden_spectra');

%% 4. Autopilot design
AP = uav.designAutopilot(P, 25, TM);
report('4. AUTOPILOT (LQR with integral action, designed at 25 m/s)\n');
report('   Riccati residuals: longitudinal %.1e, lateral %.1e\n', AP.lonInfo.residual, AP.latInfo.residual);
report('   Slowest closed-loop pole: longitudinal %.3f, lateral %.3f [1/s]\n\n', ...
    max(real(AP.lonInfo.clEig)), max(real(AP.latInfo.clEig)));

%% 5. Mission simulation
t5 = tic;
mission = uav.demoMission();
out = uav.simulate(P, AP, mission, struct('turbulence', cfg.turbulence, 'seed', 1));
M   = uav.missionMetrics(out);
outCalm = uav.simulate(P, AP, mission, struct('turbulence', 'none'));
Mc  = uav.missionMetrics(outCalm);
report('5. MISSION (%g s flight, %.1f s to simulate)\n', out.t(end), toc(t5));
report('   %-26s %10s %12s\n', '', 'still air', cfg.turbulence);
report('   %-26s %10.2f %12.2f\n', 'max altitude error [m]', Mc.hMax, M.hMax);
report('   %-26s %10.2f %12.2f\n', 'max heading error [deg]', Mc.psiMax, M.psiMax);
report('   %-26s %10.2f %12.2f\n', 'RMS airspeed error [m/s]', Mc.VaRMS, M.VaRMS);
report('   %-26s %10.2f %12.2f\n', 'max sideslip [deg]', Mc.betaMax, M.betaMax);
report('   %-26s %10.2f %12.2f\n\n', 'max bank [deg]', Mc.phiMax, M.phiMax);
viz.saveFigure(viz.missionPlot(out, M), outDir, '06_mission_response');
viz.saveFigure(viz.trajectoryPlot(out), outDir, '07_flight_path_3d');

%% 6. Monte Carlo robustness
mcFile = fullfile(outDir, 'montecarlo.mat');
t6 = tic;
if cfg.reuseMonteCarlo && exist(mcFile, 'file')
    load(mcFile, 'MC');
    mcNote = 'loaded from results/montecarlo.mat';
else
    MC = uav.monteCarlo(P, AP, mission, cfg.nMonteCarlo);
    save(mcFile, 'MC', '-v7');
    mcNote = sprintf('%.0f s', toc(t6));
end
report('6. MONTE CARLO (%d runs, %s)\n', MC.nRuns, mcNote);
report('   pass rate %.1f%%, diverged %d\n', 100*MC.passRate, MC.divergedCount);
report('   max altitude error [m]   mean %.2f  95th pct %.2f  worst %.2f\n', ...
    MC.stats.hMax.mean, MC.stats.hMax.p95, MC.stats.hMax.max);
report('   max heading error [deg]  mean %.2f  95th pct %.2f  worst %.2f\n', ...
    MC.stats.psiMax.mean, MC.stats.psiMax.p95, MC.stats.psiMax.max);
report('   max bank [deg]           mean %.1f  95th pct %.1f  worst %.1f\n\n', ...
    MC.stats.phiMax.mean, MC.stats.phiMax.p95, MC.stats.phiMax.max);
viz.saveFigure(viz.monteCarloPlot(MC), outDir, '08_monte_carlo');

%% 7. Save
save(fullfile(outDir, 'results.mat'), 'P', 'TM', 'trim0', 'lin', 'md', 'S', 'V', 'C4', ...
     'AP', 'M', 'Mc', '-v7');
report('Total run time %.0f s. Figures and data are in results/\n', toc(T0));
fclose(fid);
