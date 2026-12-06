function root = setup_paths()
%SETUP_PATHS  Add SCARA4_Complete MATLAB folders to the path and run calibration/s4_setup.
root = fileparts(mfilename('fullpath'));
if isempty(root), root = pwd; end

dirs = {
    root
    fullfile(root, 'sim', 'simscape')
    fullfile(root, 'sim', 'simscape', 'lib')
    fullfile(root, 'sim', 'simscape', 'control_gui')
    fullfile(root, 'sim', 'control')
    fullfile(root, 'tests')
    fullfile(root, 'tools')
    fullfile(root, 'tools', 'capture')
};
for k = 1:numel(dirs)
    if isfolder(dirs{k})
        addpath(dirs{k});
    end
end

calSetup = fullfile(root, 'calibration', 's4_setup.m');
if isfile(calSetup)
    addpath(fullfile(root, 'calibration'));
    s4_setup();
end
end
