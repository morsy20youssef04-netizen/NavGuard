function startup_navguard()
% STARTUP_NAVGUARD  Add the NavGuard source tree to the MATLAB path.

root = fileparts(mfilename('fullpath'));

addpath(fullfile(root, 'config'));
addpath(fullfile(root, 'src', 'dynamics'));
addpath(fullfile(root, 'src', 'control'));
addpath(fullfile(root, 'src', 'sim'));
addpath(fullfile(root, 'src', 'util'));
addpath(fullfile(root, 'src', 'plotting'));
addpath(fullfile(root, 'scripts'));

fprintf('NavGuard paths added (root: %s)\n', root);

end