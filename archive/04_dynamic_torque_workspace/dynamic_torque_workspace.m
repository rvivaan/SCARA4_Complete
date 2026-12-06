%% dynamic_torque_workspace.m
% Dynamic motor torque and current over the ENTIRE workspace (inverse dynamics with the
% same CAD mass model as the control-stack simulation).
%
% Part A - worst-case map. The planar inertia depends only on the elbow angle q2 and
%   the J3 angle q3 (not on q1 or z). For every (q2, q3) on a grid, the motor torque is
%   evaluated at all corner combinations of joint speed {-vmax, 0, +vmax} and
%   acceleration {-amax, +amax} -> worst torque each motor can ever see there
%   (conservative: the quintic never reaches peak speed and peak acceleration together).
%   The available torque is taken at the speed of that corner (torque-speed curve).
% Part B - Monte Carlo of real planner moves. Random start/goal pairs inside the joint
%   limits, timed exactly like trajectory_planner_fcn (synchronised quintic), torques
%   sampled along each move. Gives realistic peaks, the operating points on the
%   torque-speed plane, and the peak currents.
% Part C - (optional) compares with the time-domain run of 01_control_stack if
%   control_stack_results.mat exists.

clear; clc; close all;
here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
addpath(fullfile(here,'..','common'));
scara4_params;
names = {'J1','Z','J2','J3'};
Tav0 = P.Km(1:4).*P.I_pk(1:4);

%% ---------------- Part A: worst-case map over (q2, q3) ----------------
q2v = linspace(P.q_min(3), P.q_max(3), 41);
q3v = linspace(P.q_min(4), P.q_max(4), 13);
sv  = [-1 0 1];  sa = [-1 1];
Wc  = zeros(numel(q2v), numel(q3v), 4);          % worst |Tm|
Mg  = inf(numel(q2v), numel(q3v), 4);            % worst margin T_avail/|Tm|
tic;
for i = 1:numel(q2v)
    for j = 1:numel(q3v)
        q = [0; 0; q2v(i); q3v(j)];
        for a1 = sv, for a2 = sv, for a3 = sv
            for b1 = sa, for b2 = sa, for b3 = sa
                qd  = [a1*P.vmax(1); 0; a2*P.vmax(3); a3*P.vmax(4)];
                qdd = [b1*P.amax(1); 0; b2*P.amax(3); b3*P.amax(4)];
                Tm  = abs(scara4_inverse_dynamics(q, qd, qdd, P));
                w   = abs(P.N.*qd);
                for k = [1 3 4]
                    Wc(i,j,k) = max(Wc(i,j,k), Tm(k));
                    Mg(i,j,k) = min(Mg(i,j,k), torque_speed_limit(w(k), P, k)/Tm(k));
                end
            end, end, end
        end, end, end
    end
end
% Z: independent of pose. Worst = accelerating up at full speed (plus a downward tip force)
TzUp  = scara4_inverse_dynamics([0;0;0;0], [0; P.vmax(2); 0; 0], [0; P.amax(2); 0; 0], P, [0;0;-P.F_tip_v]);
Wc(:,:,2) = abs(TzUp(2));
Mg(:,:,2) = torque_speed_limit(P.N(2)*P.vmax(2), P, 2)/abs(TzUp(2));
fprintf('Part A done in %.1f s\n', toc);

fprintf('\n=========== PART A: WORST-CASE DYNAMIC MOTOR TORQUE (whole workspace) ===========\n');
fprintf('%-4s %12s %12s %12s %14s %12s\n','Axis','T worst','I pk worst','I rms worst','T avail @0','min margin');
fprintf('%-4s %12s %12s %12s %14s %12s\n','','[mN m]','[A]','[A]','[mN m]','(speed-dep.)');
for k = 1:4
    T = max(max(Wc(:,:,k)));
    fprintf('%-4s %12.1f %12.3f %12.3f %14.0f %11.2fx\n', names{k}, 1e3*T, T/P.Km(k), T/P.Km(k)/sqrt(2), 1e3*Tav0(k), min(min(Mg(:,:,k))));
end

figure('Name','Worst-case dynamic torque map','Color','w');
for k = [1 3 4]
    subplot(1,3,find([1 3 4]==k));
    imagesc(rad2deg(q3v), rad2deg(q2v), 1e3*Wc(:,:,k)); axis xy; colorbar;
    xlabel('q_3 [deg]'); ylabel('q_2 elbow [deg]'); title([names{k} ' worst |T_m| [mN m]']);
end

%% ---------------- Part B: Monte Carlo of planner moves ----------------
rs = RandStream('mt19937ar','Seed',3);  nMoves = 400;  ns = 120;
qlo = P.q_min;  qhi = P.q_max;
pk = zeros(nMoves, 4);  pkw = zeros(nMoves,4);  ops = [];  startR = zeros(nMoves,1);
tic;
for m = 1:nMoves
    qs = qlo + rand(rs,4,1).*(qhi - qlo);  qg = qlo + rand(rs,4,1).*(qhi - qlo);
    d  = abs(qg - qs);
    T  = max([0.05; 1.875*d./P.vmax; sqrt(5.7735*d./P.amax)]);
    f2 = qs(1) + qs(3);
    startR(m) = norm([P.L1*cos(qs(1)) + P.L2*cos(f2); P.L1*sin(qs(1)) + P.L2*sin(f2)]);
    for tau = linspace(0, 1, ns)
        s   = 10*tau^3 - 15*tau^4 + 6*tau^5;
        sd  = (30*tau^2 - 60*tau^3 + 30*tau^4)/T;
        sdd = (60*tau - 180*tau^2 + 120*tau^3)/T^2;
        q = qs + (qg - qs)*s;  qd = (qg - qs)*sd;  qdd = (qg - qs)*sdd;
        Tm = scara4_inverse_dynamics(q, qd, qdd, P);
        w  = P.N.*qd;
        [pk(m,:), ix] = max([pk(m,:); abs(Tm.')]);
        pkw(m, ix == 2) = abs(w(ix == 2)).';
        if mod(round(tau*(ns-1)), 6) == 0, ops = [ops; abs(w.') abs(Tm.')]; end %#ok<AGROW>
    end
end
fprintf('Part B done in %.1f s (%d moves)\n', toc, nMoves);
fprintf('\n=========== PART B: PLANNER MOVES (%d random moves) ===========\n', nMoves);
fprintf('%-4s %12s %12s %12s %12s %14s\n','Axis','T peak','T 95th pct','I pk peak','I rms peak','margin @speed');
for k = 1:4
    [Tp, im] = max(pk(:,k));
    mg = torque_speed_limit(pkw(im,k), P, k)/Tp;
    fprintf('%-4s %10.1f mN %10.1f mN %10.3f A %10.3f A %13.2fx\n', names{k}, 1e3*Tp, 1e3*pct95(pk(:,k)), ...
        Tp/P.Km(k), Tp/P.Km(k)/sqrt(2), mg);
end

figure('Name','Operating points on the torque-speed curve','Color','w');
for k = 1:4
    subplot(2,2,k); hold on; grid on;
    wmax = max([ops(:,k); P.f_step_max*P.step_ang]);
    wv = linspace(0, wmax*1.1, 200);
    plot(wv, 1e3*torque_speed_limit(wv, P, k), 'r-', 'LineWidth', 2);
    plot(ops(:,k), 1e3*ops(:,4+k), '.', 'Color', [0.2 0.4 0.8], 'MarkerSize', 4);
    xline(P.f_step_max*P.step_ang, 'k--', 'STEP limit');
    xlabel('motor speed [rad/s]'); ylabel('|T_m| [mN m]'); title(names{k});
    legend('available torque','planner moves','Location','northeast');
end
figure('Name','Peak J1 torque vs starting reach','Color','w');
scatter(1e3*startR, 1e3*pk(:,1), 12, 'filled'); grid on;
xlabel('start reach from J1 [mm]'); ylabel('peak J1 motor torque [mN m]');

%% ---------------- Part C: compare with the time-domain run ----------------
f = fullfile(here,'..','01_control_stack','control_stack_results.mat');
if exist(f, 'file')
    L = load(f);
    fprintf('\nPart C - time-domain run (01_control_stack): peak |T_m| [mN m] J1 Z J2 J3 = %s\n', ...
        mat2str(round(1e3*max(L.R.Tm(:,1:4)))));
end
D.worst = squeeze(max(max(Wc,[],1),[],2));  D.moves_peak = max(pk).';
save(fullfile(here,'dynamic_results.mat'), 'D', 'Wc', 'Mg', 'pk', 'q2v', 'q3v');

function v = pct95(x)
% 95th percentile without the Statistics Toolbox
x = sort(x(:));  v = x(max(1, ceil(0.95*numel(x))));
end
