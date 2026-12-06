function results = runSections(file)
%RUNSECTIONS Run a MATLAB script-based test file section by section (for GNU Octave).
%   results = runSections(file) mimics MATLAB's runtests for script-based
%   tests: the code before the first %% line is shared setup, and each %%
%   section runs as an isolated test in its own workspace. Prints PASS/FAIL
%   for each test and returns a struct array (Name, Passed, Duration, Message).

txt   = fileread(file);
lines = regexp(txt, '\r?\n', 'split');
isHdr = cellfun(@(s) strncmp(strtrim(s), '%%', 2), lines);
hdr   = find(isHdr);
nl    = sprintf('\n');
setup = strjoin(lines(1:hdr(1)-1), nl);

results = struct('Name', {}, 'Passed', {}, 'Duration', {}, 'Message', {});
for k = 1:numel(hdr)
    name = strtrim(lines{hdr(k)}(3:end));
    last = numel(lines);
    if k < numel(hdr), last = hdr(k+1) - 1; end
    body = strjoin(lines(hdr(k)+1:last), nl);
    t0 = tic;  ok = true;  msg = '';
    try
        evalIsolated([setup nl body]);
    catch err
        ok = false;  msg = err.message;
    end
    results(k) = struct('Name', name, 'Passed', ok, 'Duration', toc(t0), 'Message', msg);
    status = 'PASS';
    if ~ok, status = 'FAIL'; end
    fprintf('  [%s] %-62s %6.1f s  %s\n', status, name, results(k).Duration, msg);
end
end

function evalIsolated(code)
% runs in its own workspace, so tests cannot see each other's variables
eval(code);
end
