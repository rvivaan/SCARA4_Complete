% SCARA4_foc_sim.m  Run the single-axis FOC closed-loop Simulink model.
%
% Uses the same parameters, trajectory (firmware planner) and plant mechanics
% as SCARA4_control_sim.m, but replaces the STEP/DIR stepper drive by a
% field-oriented current controller on an ideal two-phase stepper:
%   position PI + feed-forward (1 kHz) -> speed PI (5 kHz) -> id/iq PI (20 kHz).
%
%   AXIS = 1;  SCARA4_foc_sim     % 1=J1, 2=Z, 3=J2, 4=J3 (default 1)
%   F_over = struct('BW_SPD', 40); SCARA4_foc_sim   % optional overrides of scara4_foc_params fields
%
% Needs MATLAB + Simulink (no Simscape). Builds SCARA4_foc_loop.slx if it is
% missing. Results: data/results/SCARA4_foc_<axis>.png / .mat.
% J3 motor values are ASSUMED (see scara4_ctrl_params.m).

if ~exist('AXIS', 'var'), AXIS = 1; end
if ~exist('F_over', 'var'), F_over = struct(); end

here = fileparts(mfilename('fullpath'));
repoRoot = fileparts(fileparts(here));
if exist('scara4_paths', 'file') ~= 2 && isfile(fullfile(repoRoot, 'setup_paths.m'))
    addpath(repoRoot); setup_paths();
end
paths = scara4_paths();
if ~isfolder(paths.resultsDir), mkdir(paths.resultsDir); end

F = scara4_foc_params(AXIS, F_over);

%% ---- push parameters to the base workspace (the model reads foc_* names) ----
vars = {'pl','cpos','cspd','ccur','ref_pos','ref_vel','LSB','enc_var','ia0','ib0','thm0', ...
        'dist_amp','dist_t0','dist_dur','Tpos','Tspd','Tcur','DT','Tstop','LOG_TS'};
for i = 1:numel(vars)
    assignin('base', ['foc_' vars{i}], F.(vars{i}));
end
assignin('base', 'foc_seed', F.P.SEED);

mdl = 'SCARA4_foc_loop';
mdlFile = fullfile(here, [mdl '.slx']);
if ~isfile(mdlFile), SCARA4_foc_build_model(mdl, here); end

fprintf('FOC loop, axis %s: Kpi=%.3g Kii=%.3g  Kpw=%.3g Kiw=%.3g  (Jtot=%.3g kg*m^2)\n', ...
    F.axisName, F.gains.Kpi, F.gains.Kii, F.gains.Kpw, F.gains.Kiw, F.gains.Jtot);
fprintf('Simulating %.2f s at %.1f us fixed step (ode4) ...\n', F.Tstop, F.DT*1e6);
load_system(mdlFile);
set_param(mdl, 'SimulationMode', 'normal');
simOut = sim(mdl, 'StopTime', num2str(F.Tstop, '%.6g'));
ts = simOut.get('foc_log');
t = ts.Time;  D = squeeze(ts.Data);  if size(D,1) ~= numel(t), D = D.'; end
close_system(mdl, 0);

q = D(:,1);  thm = D(:,2);  wm = D(:,3);  id = D(:,4);  iq = D(:,5);
vd = D(:,6);  vq = D(:,7);  iq_ref = D(:,8);  w_ref = D(:,9);  w_est = D(:,10);
th_enc = D(:,11);  ia = D(:,12);  ib = D(:,13);

N = F.N;
qref = interp1(F.t_ref, F.q_ref, t, 'previous', 'extrap');
qhat = (th_enc - F.base)/N;                  % encoder-derived joint position
err = qref - q;                              % joint tracking error
tEnd = F.Tstop;
mv = t < F.dist_t0;                          % exclude the disturbance window from the statistics
if strcmp(F.axisName, 'Z'), u = 'mm'; k = 1e3; else, u = 'deg'; k = 180/pi; end
R.rms = sqrt(mean(err(mv).^2))*k;  R.max = max(abs(err(mv)))*k;
R.hold = abs(err(find(t < F.dist_t0, 1, 'last')))*k;
R.iq_peak = max(abs(iq(mv)));  R.id_rms = sqrt(mean(id(mv).^2));
R.vmag_max = max(hypot(vd, vq));
R.dist_dev = max(abs(err(~mv)))*k;
fprintf('Tracking error (%s, before disturbance): rms %.4g  max %.4g | final hold %.4g\n', ...
    u, R.rms, R.max, R.hold);
fprintf('Peak iq %.3f A (limit %.3f A) | rms id %.3f A | max |v| %.2f V (limit %.1f V)\n', ...
    R.iq_peak, F.IQ_LIMIT, R.id_rms, R.vmag_max, F.VMAX_DRIVE);
if F.dist_amp ~= 0
    fprintf('Disturbance %.2f %s for %.2f s: peak deviation %.4g %s\n', F.dist_amp, ...
        ternary(strcmp(F.axisName, 'Z'), 'N', 'N*m'), F.dist_dur, R.dist_dev, u);
end

%% ---- plots ----
f = figure('Name', ['SCARA4 FOC loop - ' F.axisName], 'Position', [60 60 1100 800]);
tl = tiledlayout(f, 4, 1, 'TileSpacing', 'compact');
ax = nexttile(tl);  plot(t, qref*k, 'k--', t, q*k, 'b', t, qhat*k, 'r:'); grid on
ylabel(['joint [' u ']']);  legend('reference', 'actual', 'encoder', 'Location', 'best');
title(['Axis ' F.axisName ': FOC closed loop']);
ax(2) = nexttile(tl);  plot(t, err*k, 'b'); grid on;  ylabel(['error [' u ']']);
ax(3) = nexttile(tl);  plot(t, iq_ref, 'k--', t, iq, 'b', t, id, 'r'); grid on
ylabel('current [A]');  legend('iq ref', 'iq', 'id', 'Location', 'best');
ax(4) = nexttile(tl);  plot(t, w_ref, 'k--', t, w_est, 'b', t, wm, 'g:'); grid on
ylabel('motor speed [rad/s]');  xlabel('time [s]');  legend('command', 'estimate', 'true', 'Location', 'best');
linkaxes(ax, 'x');
exportgraphics(f, fullfile(paths.resultsDir, ['SCARA4_foc_' F.axisName '.png']), 'Resolution', 150);
save(fullfile(paths.resultsDir, ['SCARA4_foc_' F.axisName '.mat']), 'F', 'R', 't', 'q', 'qref', 'qhat', ...
    'iq', 'id', 'iq_ref', 'vd', 'vq', 'w_ref', 'w_est', 'wm', 'ia', 'ib');
fprintf('Saved SCARA4_foc_%s.png / .mat in %s\n', F.axisName, paths.resultsDir);

function r = ternary(c, a, b)
if c, r = a; else, r = b; end
end
