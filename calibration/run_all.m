%% RUN_ALL  SCARA4: paper implementation (POE-P-GMM calibration) + firmware-equivalent
%  control + visual simulation.  Paper: Luo et al., "Robotic Kinematic Calibration with
%  Only Position Data and Consideration of Non-geometric Errors Using POE-Based Model
%  and Gaussian Mixture Models", IROS 2023.
%
%  1. self-tests of the maths
%  2. visual calibration demo on a simulated SCARA4 (stages 1-4 of the paper)
%  3. paper-style result figure (Fig. 2 / Table I)
%  4. visual dispensing job: nominal vs calibrated model, closed-loop stepper control
%  5. export of the calibrated model to the firmware (firmware/include/scara4_calib_params.h)
%  Run time: about 3-6 minutes (most of it is the control simulation in step 4).
clear; close all; clc;
root = s4_setup();
S = s4_params();
rng(S.C.seed);

if ~s4_test_all(), error('Self-tests failed - fix before continuing.'); end

A = s4_actual_robot(S);                      % the "real" robot (unknown to the calibration)
res = s4_demo_calibration(S, A);             % stages 1-4 with animation
s4_plot_results(res);                        % paper Fig. 2 / Table I
job = s4_demo_dispense(S, A, res.models);    % control + task with nominal vs calibrated model

rackQ = job.run{2}.WP(2:end-1, :);           % calibrated joint targets of the job
if exist('scara4_paths', 'file') == 2
    paths = scara4_paths();
    fwInc = paths.firmwareInclude;
    resDir = paths.resultsDir;
else
    repoRoot = fileparts(root);
    fwInc = fullfile(repoRoot, 'firmware', 'include');
    resDir = fullfile(repoRoot, 'data', 'results');
end
if ~isfolder(resDir), mkdir(resDir); end
s4_export_firmware(res.models{5}, S, fullfile(fwInc, 'scara4_calib_params.h'), rackQ);
save(fullfile(resDir, 'scara4_results.mat'), 'res', 'job', 'S', 'A');
fprintf('Saved %s\n', fullfile(resDir, 'scara4_results.mat'));
