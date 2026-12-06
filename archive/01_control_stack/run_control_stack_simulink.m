%% run_control_stack_simulink.m
% Runs SCARA4_ControlStack.slx and shows the same printout / figures as the MATLAB runner.
here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
addpath(here, fullfile(here,'blocks'), fullfile(here,'..','common'));
scara4_params;  assignin('base', 'P', P);
mdl = 'SCARA4_ControlStack';
if ~exist(fullfile(here, [mdl '.slx']), 'file'), build_control_stack_model; end
load_system(fullfile(here, [mdl '.slx']));
tic;  out = sim(mdl);  fprintf('Simulated in %.1f s\n', toc);
g  = @(n) out.get(n);
ts = g('log_state');  R.t = ts.Time;  nT = numel(R.t);
D  = @(n) reshapeTS(g(n), nT);
R.state = D('log_state'); R.vial = D('log_vial'); R.pump = D('log_pump'); R.nerr = D('log_nerr');
R.qref = D('log_qref'); R.qdref = D('log_qdref'); R.thcmd = D('log_thcmd'); R.th = D('log_theta');
R.q = R.th(:,1:4)./P.N.';  R.fstep = D('log_fstep'); R.ok = D('log_ok'); R.nresync = D('log_nresync');
R.epos = D('log_epos'); R.Tm = abs(D('log_Tm')); R.Ieff = D('log_Ieff');
R.V = D('log_V'); R.spill = D('log_spill'); R.fill = D('log_fill'); R.adc = D('log_adc'); R.mux = D('log_mux');
R.xyz = D('log_xyz'); R.xyzref = D('log_xyzref'); R.err = D('log_err');
pts = g('log_pts');  R.pts = reshape(permute(pts.Data, [3 1 2]), nT, 2, 4);
plot_control_results(R, P);
save(fullfile(here, 'control_stack_results_simulink.mat'), 'R', 'P');

function X = reshapeTS(ts, nT)
X = squeeze(ts.Data);
if size(X,1) ~= nT, X = X.'; end
end
