%RUNALLTESTS Run the test suite in MATLAB or GNU Octave.
%   In MATLAB this uses the unit-test framework (runtests) and prints a
%   results table. In Octave the same test file runs section by section
%   through tests/runSections.m, with the same isolation between tests.

root = fileparts(mfilename('fullpath'));
addpath(root);
isOctave = exist('OCTAVE_VERSION', 'builtin') > 0;

if ~isOctave
    results = runtests(fullfile(root, 'tests'));
    disp(table(results));
    fprintf('\n%d passed, %d failed, %.1f s total\n', nnz([results.Passed]), ...
            nnz([results.Failed]), sum([results.Duration]));
    assert(all([results.Passed]), 'Some tests failed.');
else
    addpath(fullfile(root, 'tests'));
    results = runSections(fullfile(root, 'tests', 'test_uavsim.m'));
    fprintf('\n%d passed, %d failed, %.1f s total\n', nnz([results.Passed]), ...
            nnz(~[results.Passed]), sum([results.Duration]));
    assert(all([results.Passed]), 'Some tests failed.');
end
