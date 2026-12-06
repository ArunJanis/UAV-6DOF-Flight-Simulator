function MC = mcSummarise(MC)
%MCSUMMARISE Pass rate and statistics of the Monte Carlo metrics.
%   MC = uav.mcSummarise(MC) fills MC.nRuns, MC.passRate,
%   MC.divergedCount and MC.stats.<metric> (mean, std, p95, max) from
%   MC.metricMat. Runs that were not executed (NaN rows) are ignored, so
%   results from several machines can be merged row-wise and re-summarised.
done = all(isfinite(MC.metricMat(:, 1:10)), 2) | MC.metricMat(:, 11) == 1;
M = MC.metricMat(done, :);
MC.nRuns    = size(M, 1);
MC.passRate = mean(M(:, 12));
MC.divergedCount = sum(M(:, 11));
names = MC.metricNames(1:10);
for k = 1:numel(names)
    col = M(:, k);
    MC.stats.(names{k}) = struct('mean', mean(col), 'std', std(col), ...
        'p95', prctileLocal(col, 95), 'max', max(col));
end
end

% =====================================================================
function v = prctileLocal(x, p)
% percentile without the Statistics Toolbox (linear interpolation)
x = sort(x(isfinite(x)));
if isempty(x), v = NaN; return; end
r = 1 + (numel(x) - 1) * p / 100;
lo = floor(r); hi = ceil(r);
v = x(lo) + (r - lo) * (x(hi) - x(lo));
end

