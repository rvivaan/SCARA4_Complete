function plot_control_results(R, P)
%PLOT_CONTROL_RESULTS  Summary printout + figures for a control-stack run.
fs  = 2*pi/200;
Vf  = R.V(end,:).';  filled = setdiff(1:9, find(P.V0 >= P.V_tgt));
iDone = find(R.state == 6, 1);
fprintf('\n=========== CONTROL STACK RESULTS ===========\n');
fprintf('Feedback loop: %s | knock on J1: %s\n', onoff(P.closed_loop), onoff(P.dist.T > 0));
fprintf('Final vial volumes [uL] (target %.0f):\n', P.V_tgt);  disp(round(Vf.',1));
fprintf('Overshoot (filled vials): mean %.1f uL | spill %.2f uL | dispense time-outs %d\n', ...
    mean(Vf(filled)) - P.V_tgt, R.spill(end), R.nerr(end));
if isempty(iDone), fprintf('Sequence NOT finished in %.0f s\n', P.StopTime);
else, fprintf('Sequence finished at %.2f s\n', R.t(iDone)); end
fprintf('Nozzle tracking error: max %.3f mm while moving, %.4f mm at the end\n', max(R.err), R.err(end));
fprintf('Max motor position error [full steps] J1 Z J2 J3: %s\n', mat2str(round(max(abs(R.epos))/fs, 2)));
fprintf('Slip corrections J1 Z J2 J3: %s | time not in position: %.2f s\n', mat2str(R.nresync(end,1:4)), sum(R.ok < 0.5)*P.Ts);
fprintf('Peak STEP rate [kHz] J1 Z J2 J3 Pump: %s (limit %.0f)\n', mat2str(round(max(abs(R.fstep))/1e3, 2)), P.f_step_max/1e3);
fprintf('Peak motor torque [mN m]: %s (available at standstill %s)\n', ...
    mat2str(round(1e3*max(R.Tm))), mat2str(round(1e3*(P.Km.*P.I_pk).')));
fprintf('Peak torque-producing current [A peak]: %s (set %s)\n', mat2str(round(max(R.Ieff),2)), mat2str(round(P.I_pk.',2)));

figure('Name','Sequence & tracking','Color','w');
subplot(3,1,1); stairs(R.t, R.state, 'LineWidth', 1.2); grid on; yticks(0:6);
yticklabels({'INIT','MOVE','LOWER','DISPENSE','RAISE','HOME','DONE'}); title('Supervisor state');
subplot(3,1,2); plot(R.t, R.err); grid on; ylabel('|e_{xy}| [mm]'); title('Nozzle tracking error');
subplot(3,1,3); plot(R.t, 1e3*R.xyz(:,3), R.t, 1e3*R.xyzref(:,3), '--'); grid on;
ylabel('z [mm]'); xlabel('t [s]'); legend('actual','reference'); title('Z platform');

figure('Name','Trajectory planner & feedback loop','Color','w');
lbl = {'J1','Z','J2','J3'};
for j = 1:4
    subplot(4,2,2*j-1); plot(R.t, R.qdref(:,j).*P.N(j)); grid on; ylabel([lbl{j} ' \omega_{ff}']);
    if j == 1, title('Feed-forward motor speed from planner [rad/s]'); end
    subplot(4,2,2*j);   plot(R.t, R.epos(:,j)/fs); grid on; ylabel([lbl{j} ' e']);
    if j == 1, title('Encoder position error [full steps]'); end
end
xlabel('t [s]');

figure('Name','Workspace','Color','w'); hold on; axis equal; grid on;
plot(1e3*R.xyz(:,1), 1e3*R.xyz(:,2), 'b');
plot(1e3*P.vial_x, 1e3*P.vial_y, 'ro', 'MarkerSize', 10, 'LineWidth', 1.5);
text(1e3*P.vial_x + 3, 1e3*P.vial_y + 3, string(1:9));
pts = squeeze(R.pts(1,:,:));  plot(1e3*pts(1,:), 1e3*pts(2,:), 'k-o', 'LineWidth', 2);
xlabel('x [mm]'); ylabel('y [mm]'); title('Nozzle path (black: arm at the CAD/home pose)');

figure('Name','Dispensing & sensing','Color','w');
subplot(3,1,1); plot(R.t, R.V); yline(P.V_tgt, 'k--'); grid on; ylabel('V [uL]'); title('Vial volumes');
subplot(3,1,2); stairs(R.t, R.adc); yline(P.code_th, 'r--', 'threshold'); grid on; ylabel('ADC code');
subplot(3,1,3); imagesc(R.t, 1:9, R.fill.'); colormap(gca, [1 1 1; 0.2 0.6 0.2]);
ylabel('vial'); xlabel('t [s]'); title('FULL flags');

figure('Name','Drives','Color','w');
subplot(3,1,1); plot(R.t, R.fstep/1e3); grid on; ylabel('f_{STEP} [kHz]'); legend('J1','Z','J2','J3','Pump');
subplot(3,1,2); plot(R.t, 1e3*R.Tm); grid on; ylabel('|T_m| [mN m]');
subplot(3,1,3); plot(R.t, R.Ieff); grid on; ylabel('I torque-producing [A]'); xlabel('t [s]');
end

function s = onoff(x)
if x, s = 'ON'; else, s = 'OFF'; end
end
