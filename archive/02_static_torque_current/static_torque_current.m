%% static_torque_current.m
% Peak STATIC motor torque and peak motor current over the entire workspace.
%
% Static = the robot holding still at a pose. Loads per joint:
%   J1, J2, J3 (vertical axes): gravity gives NO torque about a vertical axis; the
%        cantilever moment goes into the bearings. The motor must hold
%          - static (breakaway) friction  P.Fc
%          - a horizontal tip force P.F_tip_h in the WORST direction:
%            tau = F_h * (horizontal distance from the joint axis to the tip)
%   Z  : lift the whole moving mass  m_z*g, plus a vertical tip force P.F_tip_v
%        and breakaway friction; through the leadscrew (efficiency P.eta_z):
%            T_motor = F * lead / (2*pi*eta)
%   Pump: plunger friction P.Fp through its leadscrew.
% Motor torque = joint torque / transmission ratio.
% Required current: torque = Km * I (peak phase current, field 1 full step ahead),
%   I_rms = I_peak / sqrt(2). Compared with the TMC2209 settings IRUN and IHOLD.
% Static deflection: a stepper is a spring at standstill; the rotor sits
%   asin(T/T_max)/Nr behind the field. Shown at the nozzle (open loop); with the
%   encoder feedback loop the integrator removes it.

clear; clc; close all;
here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
addpath(fullfile(here,'..','common'));
scara4_params;

% ---------------- workspace grid (joint limits) ----------------
n1 = 37;  n2 = 61;  n3 = 25;
q1v = linspace(P.q_min(1), P.q_max(1), n1);
q2v = linspace(P.q_min(3), P.q_max(3), n2);
q3v = linspace(P.q_min(4), P.q_max(4), n3);
[Q1, Q2, Q3] = ndgrid(q1v, q2v, q3v);
F1 = Q1;  F2 = Q1 + Q2;  F3 = F2 + Q3;
J2x = P.J1xy(1) + P.L1*cos(F1);   J2y = P.J1xy(2) + P.L1*sin(F1);
J3x = J2x + P.L2*cos(F2);         J3y = J2y + P.L2*sin(F2);
TPx = J3x + cos(F3)*P.tool_off(1) - sin(F3)*P.tool_off(2);
TPy = J3y + sin(F3)*P.tool_off(1) + cos(F3)*P.tool_off(2);
r1 = hypot(TPx - P.J1xy(1), TPy - P.J1xy(2));    % lever arms to the tip [m]
r2 = hypot(TPx - J2x, TPy - J2y);
r3 = hypot(TPx - J3x, TPy - J3y);

% ---------------- static joint loads ----------------
tauJ1 = P.F_tip_h*r1 + P.Fc(1);                  % [N m]
tauJ2 = P.F_tip_h*r2 + P.Fc(3);
tauJ3 = P.F_tip_h*r3 + P.Fc(4);
Fz    = P.m_z*P.g + P.F_tip_v + P.Fc(2);         % [N] (same at every pose)

Tm1 = tauJ1/P.N(1);  Tm2z = Fz*P.lead_z/(2*pi*P.eta_z);
Tm3 = tauJ2/P.N(3);  Tm4 = tauJ3/P.N(4);
Tmp = P.Fp*P.lead_p/(2*pi);

[T1pk, i1] = max(Tm1(:));  [T3pk, i3] = max(Tm3(:));  [T4pk, i4] = max(Tm4(:));
Tpk  = [T1pk; Tm2z; T3pk; T4pk; Tmp];            % peak static motor torque [N m]
Ireq = Tpk./P.Km;                                % peak phase current needed [A]
Ihold_pk = P.ihold_frac*P.I_pk;                  % IHOLD as peak current
Thold_av = P.Km.*Ihold_pk;   Trun_av = P.Km.*P.I_pk;
defl = asin(min(1, Tpk./Thold_av))/P.Nr;         % rotor lag at IHOLD [rad, motor]

names = {'J1','Z','J2','J3','Pump'};
fprintf('\n============ PEAK STATIC TORQUE & CURRENT (whole workspace) ============\n');
fprintf('Loads: horizontal tip force %.1f N (worst direction), vertical %.1f N, Z mass %.2f kg, eta_z %.2f\n', ...
    P.F_tip_h, P.F_tip_v, P.m_z, P.eta_z);
fprintf('%-5s %11s %11s %12s %12s %10s %10s\n', 'Motor', 'T_static', 'I_req pk', 'I_req rms', 'IHOLD rms', 'margin', 'margin');
fprintf('%-5s %11s %11s %12s %12s %10s %10s\n', '', '[mN m]', '[A]', '[A]', '[A]', 'IHOLD', 'IRUN');
for a = 1:5
    fprintf('%-5s %11.1f %11.3f %12.3f %12.3f %9.1fx %9.1fx\n', names{a}, 1e3*Tpk(a), Ireq(a), Ireq(a)/sqrt(2), ...
        P.ihold_frac*P.I_rms(a), Thold_av(a)/Tpk(a), Trun_av(a)/Tpk(a));
end
fprintf('Worst poses: J1 at reach %.1f mm, J2 at reach %.1f mm (from its axis)\n', 1e3*r1(i1), 1e3*r2(i3));
fprintf('Static stiffness check (open loop, at IHOLD): nozzle deflection J1 %.3f mm, J2 %.3f mm, Z %.4f mm\n', ...
    1e3*defl(1)/P.N(1)*r1(i1), 1e3*defl(3)/P.N(3)*r2(i3), 1e3*defl(2)/P.N(2));

S.Tpk = Tpk;  S.Ireq_pk = Ireq;  S.Ireq_rms = Ireq/sqrt(2);  S.names = names;
save(fullfile(here,'static_results.mat'), 'S');

% ---------------- figures ----------------
X = 1e3*TPx(:);  Y = 1e3*TPy(:);
figure('Name','Static torque over the workspace','Color','w');
subplot(1,2,1); scatter(X, Y, 6, 1e3*Tm1(:), 'filled'); axis equal; grid on; colorbar;
title('J1 motor static torque [mN m]'); xlabel('x [mm]'); ylabel('y [mm]');
subplot(1,2,2); scatter(X, Y, 6, 1e3*Tm3(:), 'filled'); axis equal; grid on; colorbar;
title('J2 motor static torque [mN m]'); xlabel('x [mm]'); ylabel('y [mm]');

figure('Name','Static torque & current vs limits','Color','w');
subplot(1,2,1); bar(1e3*[Tpk Thold_av Trun_av]); grid on; set(gca,'XTickLabel',names,'YScale','log');
ylabel('torque [mN m]'); legend('required (peak static)','available at IHOLD','available at IRUN','Location','northwest');
title('Peak static motor torque');
subplot(1,2,2); bar([Ireq/sqrt(2) P.ihold_frac*P.I_rms P.I_rms]); grid on; set(gca,'XTickLabel',names);
ylabel('phase current [A rms]'); legend('required','IHOLD','IRUN','Location','northwest'); title('Peak static current');
