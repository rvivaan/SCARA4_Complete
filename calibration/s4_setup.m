function root = s4_setup()
%S4_SETUP  Add the SCARA4 POE-P-GMM codebase to the MATLAB path.
%   Every function in this codebase starts with "s4_" so nothing clashes with
%   toolbox functions. No toolboxes are needed (base MATLAB R2019b or newer).
root = fileparts(mfilename('fullpath'));
addpath(root);
sub = {'config','kinematics','calibration','sim','control','visual','export','tests','cad'};
for k = 1:numel(sub)
    addpath(fullfile(root, sub{k}));
end
end
