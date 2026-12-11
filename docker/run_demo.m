% Headless demo: runs the paper's IK solution-extraction experiment
% (examples/ik_solution_extraction_experiment_{2d,3d}.m) on DEMO_N random problems
% and prints the SOS-IK vs. local-solver (fmincon -> sqp shim) statistics.
% Env: DEMO_DIM = 2|3 (default 2), DEMO_N = number of problems (default 20; paper: 1000 for 2D, 100 for 3D).
more off; warning('off', 'all');
graphics_toolkit('gnuplot'); set(0, 'defaultfigurevisible', 'off');
run(fullfile(fileparts(mfilename('fullpath')), 'setup_paths.m'));
demo_dim = str2double(getenv('DEMO_DIM')); if isnan(demo_dim), demo_dim = 2; end
demo_n = str2double(getenv('DEMO_N')); if isnan(demo_n), demo_n = 20; end
src = fullfile(sosik_root, 'examples', sprintf('ik_solution_extraction_experiment_%dd.m', demo_dim));
txt = fileread(src);
% keep the upstream script, only drop "clear all" (it would erase our settings) and
% override the number of problems
txt = strrep(txt, 'clear all; close all; clc;', '');
txt = regexprep(txt, 'n_problems = \d+;', sprintf('n_problems = %d;', demo_n), 'once');
tmp = [tempname() '.m'];
fid = fopen(tmp, 'w'); fwrite(fid, txt); fclose(fid);
fprintf('[demo] %dD experiment, %d problems (upstream script %s)\n', demo_dim, demo_n, src);
DEMO_DIM = demo_dim; DEMO_N = demo_n;
demo_t0 = clock();
source(tmp);
demo_wall = etime(clock(), demo_t0);
fprintf('\n[demo] ===== results (%dD, dof=%d, %d problems) =====\n', DEMO_DIM, dof, DEMO_N);
% (the script's own T = toc is not meaningful here: SDPT3 calls tic internally and, unlike
% MATLAB parfor workers, Octave runs the loop in the same process)
fprintf('[demo] wall time (SBSOS + local solver + analysis): %.1f s, %.2f s/problem\n', demo_wall, demo_wall/DEMO_N);
fprintf('[demo] rank-1 moment matrices (solution extracted directly): %d / %d\n', numel(rank_1_list), DEMO_N);
fprintf('[demo] relaxation gap < %.2g: %d / %d\n', gap_max, sum(feas), DEMO_N);
fprintf('[demo] SOS-IK solutions within 1e-2 of goal: %d / %d (mean pos. error %.2e)\n', num_sol, DEMO_N, mean_error_pos);
fprintf('[demo] local solver (fmincon->sqp) solutions within 1e-2: %d / %d (mean pos. error %.2e)\n', local_num_sol, DEMO_N, local_mean_error_pos);
fprintf('[demo] SOS-IK joint-limit violations: %d, local solver: %d\n', num_cvl, local_num_cvl);
ok = num_sol >= ceil(0.8 * DEMO_N);
if ok, fprintf('[demo] RESULT: PASS\n'); else, fprintf('[demo] RESULT: FAIL\n'); end
exit(~ok);
