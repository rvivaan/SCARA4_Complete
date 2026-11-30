function run_all(steps)
%RUN_ALL  Runs the whole SCARA4 package in order.
%   run_all            -> steps 1-4 (MATLAB-only versions; no Simulink needed)
%   run_all(1)         -> only step 1, run_all([2 4]) -> steps 2 and 4, etc.
%   1  Control software stack (planner + 10 kHz encoder feedback loop), full 9-vial run
%   2  Peak static torque & current over the whole workspace
%   3  Kinematic calibration (Jacobian check + POE / POE-P / GMM comparison)
%   4  Dynamic torque & current over the whole workspace
%   Simulink version of step 1: run  01_control_stack/build_control_stack_model  then
%   01_control_stack/run_control_stack_simulink.
if nargin < 1, steps = 1:4; end
root = fileparts(mfilename('fullpath'));
files = { fullfile(root,'01_control_stack','run_control_stack_matlab.m')
          fullfile(root,'02_static_torque_current','static_torque_current.m')
          {fullfile(root,'03_kinematic_calibration','check_jacobian4.m'), ...
           fullfile(root,'03_kinematic_calibration','main_calibration4.m')}
          fullfile(root,'04_dynamic_torque_workspace','dynamic_torque_workspace.m') };
titles = {'1  CONTROL SOFTWARE STACK','2  STATIC TORQUE & CURRENT','3  KINEMATIC CALIBRATION','4  DYNAMIC TORQUE & CURRENT'};
for s = steps(:).'
    fprintf('\n\n######## STEP %s ########\n', titles{s});
    f = files{s};
    if ~iscell(f), f = {f}; end
    for k = 1:numel(f), runstep(f{k}); end
end
fprintf('\nDone. Results are saved as .mat files in each step folder.\n');
end

function runstep(f)
% Each script runs in this function's own workspace, so its "clear" cannot
% remove run_all's variables.
run(f);
end
