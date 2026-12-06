%% build_control_stack_model.m
% Builds the Simulink model SCARA4_ControlStack.slx (MATLAB + Simulink only;
% no Stateflow / Simscape licence needed) from the block functions in blocks/.
%
%   MAX32690_Planner      (1 kHz)  Task_Supervisor -> Trajectory_Planner (IK + quintic, q_ref & qd_ref)
%   MAX32690_MotorControl (10 kHz) Encoder read -> Motor_Controller (PI feedback, load-angle
%                                  limiter, slip correction, STEP generation, pump steps)
%   Drives_and_Mechanics  (cont.)  TMC2209_NEMA17_x5 -> SCARA4_Mechanics -> integrators
%   Dispense_and_Sensing  (1 kHz)  Syringe_Dispenser, LevelProbe_Mux_ADC
%   Kinematics_Monitor             nozzle position + tracking error
% Rate transitions between 1 kHz and 10 kHz are inserted automatically.
%   >> build_control_stack_model
%   >> run_control_stack_simulink

clear; clc;
here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
addpath(here, fullfile(here,'blocks'), fullfile(here,'..','common'));
scara4_params;  assignin('base', 'P', P);

mdl = 'SCARA4_ControlStack';
if bdIsLoaded(mdl), close_system(mdl, 0); end
f = fullfile(here, [mdl '.slx']);  if exist(f, 'file'), delete(f); end
new_system(mdl);  load_system(mdl);
set_param(mdl, 'SolverType', 'Variable-step', 'Solver', 'ode45', 'StopTime', num2str(P.StopTime), ...
    'MaxStep', '1e-4', 'RelTol', '1e-4', 'ReturnWorkspaceOutputs', 'on', ...
    'AutoInsertRateTranBlk', 'on', ...
    'PreLoadFcn', sprintf('addpath(''%s''); scara4_params; assignin(''base'',''P'',P);', fullfile(here,'..','common')));
b = fullfile(here, 'blocks');  S = num2str(P.Ts);  SF = num2str(P.Tfb);

% ---------------- MATLAB Function blocks ----------------
addMLF(mdl,'Task_Supervisor',    fullfile(b,'supervisor_fcn.m'),          [300 60 470 200],   S,  {'t','1';'fill_in','[9 1]';'done_in','1'});
addMLF(mdl,'Trajectory_Planner', fullfile(b,'trajectory_planner_fcn.m'),  [560 60 730 160],   S,  {'t','1';'xyz_tgt','[3 1]'});
addMLF(mdl,'Motor_Controller',   fullfile(b,'motor_controller_fcn.m'),    [830 60 1010 200],  SF, {'q_ref','[4 1]';'qd_ref','[4 1]';'pump_cmd','1';'theta_meas','[5 1]'});
addMLF(mdl,'TMC2209_NEMA17_x5',  fullfile(b,'stepper_drive4_fcn.m'),      [1110 60 1280 160], '', {'theta_cmd','[5 1]';'theta','[5 1]';'omega','[5 1]'});
addMLF(mdl,'SCARA4_Mechanics',   fullfile(b,'mechanics4_fcn.m'),          [1360 60 1520 180], '', {'Tm','[5 1]';'theta','[5 1]';'omega','[5 1]';'t','1'});
addMLF(mdl,'Syringe_Dispenser',  fullfile(b,'dispenser_fcn.m'),           [830 330 990 450],  S,  {'theta','[5 1]';'vial_idx','1';'state','1';'xy_act','[3 1]'});
addMLF(mdl,'LevelProbe_Mux_ADC', fullfile(b,'fill_sensor_fcn.m'),         [1060 330 1230 450], S, {'V_vial','[9 1]';'vial_idx','1';'state','1'});
addMLF(mdl,'Kinematics_Monitor', fullfile(b,'kinematics4_fcn.m'),         [1360 520 1520 620], '', {'theta','[5 1]';'q_ref','[4 1]'});

% ---------------- library blocks ----------------
add_block('simulink/Sources/Digital Clock', [mdl '/Clock'], 'SampleTime', S, 'Position', [150 80 200 110]);
add_block('simulink/Sources/Clock', [mdl '/SimTime'], 'Position', [1300 200 1330 220]);
add_block('simulink/Continuous/Integrator', [mdl '/Int_omega'], 'InitialCondition', 'P.omega0', 'Position', [1590 95 1630 125]);
add_block('simulink/Continuous/Integrator', [mdl '/Int_theta'], 'InitialCondition', 'P.theta0', 'Position', [1680 95 1720 125]);
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Encoder_Sample'], 'SampleTime', SF, 'Position', [700 230 740 260]);
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/ZOH_theta'],      'SampleTime', S,  'Position', [700 340 740 370]);
add_block('simulink/Math Operations/Product', [mdl '/DoneAndOk'], 'SampleTime', S, 'Position', [760 290 790 320]);
addUD(mdl, 'Delay_fill', 'zeros(9,1)', S, [1300 400 1340 430]);
addUD(mdl, 'Delay_done', '1',          S, [830 280 870 310]);

logs = {'log_state','log_vial','log_pump','log_nerr','log_qref','log_qdref','log_thcmd','log_fstep','log_ok', ...
        'log_nresync','log_epos','log_Tm','log_Ieff','log_theta','log_V','log_spill','log_fill','log_adc', ...
        'log_mux','log_xyz','log_xyzref','log_err','log_pts'};
for i = 1:numel(logs)
    y = 700 + 40*i;
    add_block('simulink/Sinks/To Workspace', [mdl '/' logs{i}], 'VariableName', logs{i}, ...
        'SaveFormat', 'Timeseries', 'SampleTime', S, 'Position', [1850 y 1930 y+25]);
end
add_block('simulink/Sinks/Scope', [mdl '/Scope_TipError_mm'],  'Position', [1700 540 1740 580]);
add_block('simulink/Sinks/Scope', [mdl '/Scope_PositionError'], 'Position', [1100 230 1140 270]);
add_block('simulink/Sinks/Scope', [mdl '/Scope_VialVolumes'],   'Position', [1100 520 1140 560]);

% ---------------- wiring ----------------
L = @(a,c) add_line(mdl, a, c, 'autorouting', 'on');
L('Clock/1','Task_Supervisor/1');  L('Delay_fill/1','Task_Supervisor/2');  L('Delay_done/1','Task_Supervisor/3');
L('Clock/1','Trajectory_Planner/1');  L('Task_Supervisor/1','Trajectory_Planner/2');
L('Trajectory_Planner/3','DoneAndOk/1');  L('Motor_Controller/3','DoneAndOk/2');  L('DoneAndOk/1','Delay_done/1');
L('Trajectory_Planner/1','Motor_Controller/1');  L('Trajectory_Planner/2','Motor_Controller/2');
L('Task_Supervisor/2','Motor_Controller/3');
L('Int_theta/1','Encoder_Sample/1');  L('Encoder_Sample/1','Motor_Controller/4');          % encoder feedback
L('Motor_Controller/1','TMC2209_NEMA17_x5/1');  L('Int_theta/1','TMC2209_NEMA17_x5/2');  L('Int_omega/1','TMC2209_NEMA17_x5/3');
L('TMC2209_NEMA17_x5/1','SCARA4_Mechanics/1');  L('Int_theta/1','SCARA4_Mechanics/2');  L('Int_omega/1','SCARA4_Mechanics/3');
L('SimTime/1','SCARA4_Mechanics/4');  L('SCARA4_Mechanics/1','Int_omega/1');  L('Int_omega/1','Int_theta/1');
L('Int_theta/1','ZOH_theta/1');  L('ZOH_theta/1','Syringe_Dispenser/1');
L('Task_Supervisor/3','Syringe_Dispenser/2');  L('Task_Supervisor/4','Syringe_Dispenser/3');
L('Kinematics_Monitor/1','Syringe_Dispenser/4');
L('Syringe_Dispenser/1','LevelProbe_Mux_ADC/1');  L('Task_Supervisor/3','LevelProbe_Mux_ADC/2');
L('Task_Supervisor/4','LevelProbe_Mux_ADC/3');  L('LevelProbe_Mux_ADC/1','Delay_fill/1');
L('Int_theta/1','Kinematics_Monitor/1');  L('Trajectory_Planner/1','Kinematics_Monitor/2');
L('Kinematics_Monitor/3','Scope_TipError_mm/1');  L('Motor_Controller/5','Scope_PositionError/1');
L('Syringe_Dispenser/1','Scope_VialVolumes/1');
L('Task_Supervisor/4','log_state/1');  L('Task_Supervisor/3','log_vial/1');  L('Task_Supervisor/2','log_pump/1');
L('Task_Supervisor/5','log_nerr/1');   L('Trajectory_Planner/1','log_qref/1');  L('Trajectory_Planner/2','log_qdref/1');
L('Motor_Controller/1','log_thcmd/1'); L('Motor_Controller/2','log_fstep/1');  L('Motor_Controller/3','log_ok/1');
L('Motor_Controller/4','log_nresync/1');  L('Motor_Controller/5','log_epos/1');
L('TMC2209_NEMA17_x5/1','log_Tm/1');   L('TMC2209_NEMA17_x5/2','log_Ieff/1');  L('Int_theta/1','log_theta/1');
L('Syringe_Dispenser/1','log_V/1');    L('Syringe_Dispenser/2','log_spill/1');
L('LevelProbe_Mux_ADC/1','log_fill/1');  L('LevelProbe_Mux_ADC/2','log_adc/1');  L('LevelProbe_Mux_ADC/3','log_mux/1');
L('Kinematics_Monitor/1','log_xyz/1');  L('Kinematics_Monitor/2','log_xyzref/1');  L('Kinematics_Monitor/3','log_err/1');
L('Kinematics_Monitor/4','log_pts/1');

% ---------------- group into subsystems ----------------
grp(mdl, {'Clock','Task_Supervisor','Trajectory_Planner','Delay_fill','Delay_done','DoneAndOk'}, 'MAX32690_Planner_1kHz');
grp(mdl, {'Encoder_Sample','Motor_Controller'}, 'MAX32690_MotorControl_10kHz');
grp(mdl, {'TMC2209_NEMA17_x5','SCARA4_Mechanics','Int_omega','Int_theta','SimTime'}, 'Drives_and_Mechanics');
grp(mdl, {'ZOH_theta','Syringe_Dispenser','LevelProbe_Mux_ADC'}, 'Dispense_and_Sensing');
try, Simulink.BlockDiagram.arrangeSystem(mdl); catch, end
save_system(mdl, f);
fprintf('\nBuilt %s.slx -> run  run_control_stack_simulink\n', mdl);

% =====================================================================
function addMLF(mdl, name, file, pos, S, inSizes)
blk = [mdl '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = fileread(file);
d = ch.find('-isa', 'Stateflow.Data', 'Name', 'P');
if ~isempty(d), d.Scope = 'Parameter'; try, d.Tunable = false; catch, end, end
for i = 1:size(inSizes,1)
    di = ch.find('-isa', 'Stateflow.Data', 'Name', inSizes{i,1});
    di.Props.Array.Size = inSizes{i,2};
end
if ~isempty(S)
    try, ch.ChartUpdate = 'DISCRETE'; ch.SampleTime = S; catch, end
end
end

function addUD(mdl, name, ic, S, pos)
blk = [mdl '/' name];
add_block('simulink/Discrete/Unit Delay', blk, 'SampleTime', S, 'Position', pos);
try, set_param(blk, 'InitialCondition', ic); catch, set_param(blk, 'X0', ic); end
end

function grp(mdl, names, newName)
try
    h = cellfun(@(n) get_param([mdl '/' n], 'Handle'), names);
    before = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem');
    Simulink.BlockDiagram.createSubsystem(h);
    created = setdiff(find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem'), before);
    for i = 1:numel(created)
        if ~strcmp(get_param(created{i}, 'SFBlockType'), 'MATLAB Function')
            set_param(created{i}, 'Name', newName);
        end
    end
catch err
    warning('Grouping %s skipped (%s); the model is still complete.', newName, err.message);
end
end
