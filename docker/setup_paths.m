% Path setup for sos-ik under GNU Octave (replication).
% SOSIK_ROOT: repo checkout, SBSOS_ROOT: Sparse_BSOS checkout (with replacement files applied).
sosik_root = getenv('SOSIK_ROOT'); if isempty(sosik_root), sosik_root = '/opt/sos-ik'; end
sbsos_root = getenv('SBSOS_ROOT'); if isempty(sbsos_root), sbsos_root = '/opt/Sparse_BSOS'; end
% Sparse_BSOS ships duplicate helpers in BSOS/, SPUT/ and SBSOSv2/; sos-ik uses the SBSOS
% hierarchy, so SBSOSv2 and the shared auxfun/ go to the front of the path (addpath prepends).
addpath(genpath(fullfile(sbsos_root, 'SDPT3-4.0_modified_by_KCT')));
addpath(genpath(fullfile(sbsos_root, 'certificates', 'SPUT')));
addpath(genpath(fullfile(sbsos_root, 'certificates', 'BSOS')));
addpath(genpath(fullfile(sbsos_root, 'certificates', 'SBSOSv2')));
addpath(fullfile(sbsos_root, 'certificates', 'auxfun'));
addpath(genpath(fullfile(sosik_root, 'utils')));
addpath(fullfile(sosik_root, 'analysis'));
% MATLAB-only functions (fmincon, optimoptions) replaced by sqp-based shims
addpath(fullfile(sosik_root, 'docker', 'octave_shims'));
