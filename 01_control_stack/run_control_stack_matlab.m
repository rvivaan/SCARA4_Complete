%% run_control_stack_matlab.m
% Simulates the complete control software stack + robot WITHOUT Simulink (base MATLAB),
% using exactly the same block functions as the Simulink model:
%   1 kHz : supervisor -> trajectory planner (IK + quintic, position + velocity)
%  10 kHz : 14-bit encoder read -> feedback loop -> STEP generation (motor_controller_fcn)
%           -> TMC2209/NEMA17 torque -> rigid-body dynamics (RK4, dt = 0.1 ms)
%   1 kHz : syringe dispenser, level-probe scan, kinematics
% Usage:  >> run_control_stack_matlab          (about 2-5 min)
%         >> animate_scara4(R, P)               (optional)
% Switches (edit scara4_params.m): P.closed_loop (1/0), P.dist.T = 0 (no knock).

clear functions;
here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
addpath(here, fullfile(here,'blocks'), fullfile(here,'..','common'));
scara4_params;

Ts = P.Ts;  nsub = round(Ts/P.Tfb);  dt = P.Tfb;  nT = round(P.StopTime/Ts);
th = P.theta0;  om = P.omega0;  fill_d = zeros(9,1);  done_d = 1;

R.t = (0:nT-1)'*Ts;
z1 = zeros(nT,1);  R.state = z1; R.vial = z1; R.pump = z1; R.nerr = z1; R.ok = z1; R.spill = z1;
R.adc = z1; R.mux = z1; R.err = z1;
R.qref = zeros(nT,4); R.qdref = zeros(nT,4); R.q = zeros(nT,4); R.epos = zeros(nT,4);
R.thcmd = zeros(nT,5); R.th = zeros(nT,5); R.om = zeros(nT,5); R.fstep = zeros(nT,5);
R.Tm = zeros(nT,5); R.Ieff = zeros(nT,5); R.nresync = zeros(nT,5);
R.V = zeros(nT,9); R.fill = zeros(nT,9); R.xyz = zeros(nT,3); R.xyzref = zeros(nT,3); R.pts = zeros(nT,2,4);

tic;
for n = 1:nT
    t = R.t(n);
    [xyz_tgt, pump_cmd, vial_idx, state, n_err] = supervisor_fcn(t, fill_d, done_d, P);
    [q_ref, qd_ref, done] = trajectory_planner_fcn(t, xyz_tgt, P);
    okall = 1;  Tpk = zeros(5,1);  Ipk = zeros(5,1);  fsum = zeros(5,1);
    for k = 1:nsub
        tk = t + (k-1)*dt;
        [thc, fst, ok, nrs, epos] = motor_controller_fcn(q_ref, qd_ref, pump_cmd, th, P);
        okall = okall*ok;  fsum = fsum + fst;
        % RK4 with the field angle held for one feedback period
        [T1, Ie] = stepper_drive4_fcn(thc, th, om, P);  a1 = mechanics4_fcn(T1, th, om, tk, P);
        T2 = stepper_drive4_fcn(thc, th+dt/2*om, om+dt/2*a1, P);
        a2 = mechanics4_fcn(T2, th+dt/2*om, om+dt/2*a1, tk+dt/2, P);   k2t = om+dt/2*a1;
        T3 = stepper_drive4_fcn(thc, th+dt/2*k2t, om+dt/2*a2, P);
        a3 = mechanics4_fcn(T3, th+dt/2*k2t, om+dt/2*a2, tk+dt/2, P);  k3t = om+dt/2*a2;
        T4 = stepper_drive4_fcn(thc, th+dt*k3t, om+dt*a3, P);
        a4 = mechanics4_fcn(T4, th+dt*k3t, om+dt*a3, tk+dt, P);        k4t = om+dt*a3;
        th = th + dt/6*(om + 2*k2t + 2*k3t + k4t);
        om = om + dt/6*(a1 + 2*a2 + 2*a3 + a4);
        Tpk = max(Tpk, abs(T1));  Ipk = max(Ipk, Ie.*abs(sin(P.Nr*(thc - th))));
    end
    [xa, xr, e, pts] = kinematics4_fcn(th, q_ref, P);
    [V, Vsp] = dispenser_fcn(th, vial_idx, state, xa, P);
    [fl, adc, mux] = fill_sensor_fcn(V, vial_idx, state, P);
    fill_d = fl;  done_d = done*okall;        % 1-tick delay; wait while an axis is off

    R.state(n) = state; R.vial(n) = vial_idx; R.pump(n) = pump_cmd; R.nerr(n) = n_err; R.ok(n) = okall;
    R.qref(n,:) = q_ref.'; R.qdref(n,:) = qd_ref.'; R.q(n,:) = (th(1:4)./P.N).'; R.epos(n,:) = epos.';
    R.thcmd(n,:) = thc.'; R.th(n,:) = th.'; R.om(n,:) = om.'; R.fstep(n,:) = (fsum/nsub).';
    R.Tm(n,:) = Tpk.'; R.Ieff(n,:) = Ipk.'; R.nresync(n,:) = nrs.';
    R.V(n,:) = V.'; R.spill(n) = Vsp; R.fill(n,:) = fl.'; R.adc(n) = adc; R.mux(n) = mux;
    R.xyz(n,:) = xa.'; R.xyzref(n,:) = xr.'; R.err(n) = e; R.pts(n,:,:) = reshape(pts, 1, 2, 4);
end
fprintf('Simulated %.0f s in %.1f s wall time\n', P.StopTime, toc);
plot_control_results(R, P);
save(fullfile(here, 'control_stack_results.mat'), 'R', 'P');
