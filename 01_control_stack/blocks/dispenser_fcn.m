function [V_vial, V_spill, V_plunger] = dispenser_fcn(theta, vial_idx, state, xy_act, P)
%DISPENSER_FCN  Syringe pump (axis 5) + tubing lag -> volumes in the 9 vials [uL].
%   Liquid lands in vial k only while the nozzle is lowered (states 2..4) AND the
%   actual nozzle is within P.vial_r of the vial centre; otherwise it is spilled.
%#codegen
persistent Vout Vprev Vv Vs th0
if isempty(Vout)
    Vout = 0; Vprev = 0; Vv = P.V0; Vs = 0; th0 = P.theta0(5);
end
V_plunger = (theta(5) - th0)/(2*pi)*P.ul_per_rev;
Vout = Vout + (V_plunger - Vout)*P.Ts/P.tau_f;
dV = Vout - Vprev;  Vprev = Vout;
k = min(9, max(1, round(vial_idx)));
if state >= 2 && state <= 4 && norm(xy_act(1:2) - [P.vial_x(k); P.vial_y(k)]) < P.vial_r
    Vv(k) = Vv(k) + dV;
else
    Vs = Vs + dV;
end
V_vial = Vv;  V_spill = Vs;
end
