function [T_av, I_av] = torque_speed_limit(w, P, axis_idx)
%TORQUE_SPEED_LIMIT  Available motor torque at motor speed w [rad/s] (same model as stepper_drive4_fcn).
%   The TMC2209 regulates the phase current to I_pk until back-EMF and winding
%   inductance limit it: I = (Vs - Km w) / sqrt(R^2 + (Nr w L)^2).
a = axis_idx;  w = abs(w);
I_av = min(P.I_pk(a), max(0, P.Vs - P.Km(a).*w) ./ sqrt(P.Rph(a)^2 + (P.Nr*w*P.Lph(a)).^2));
T_av = P.Km(a).*I_av;
end
