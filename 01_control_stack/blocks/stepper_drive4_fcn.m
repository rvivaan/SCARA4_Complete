function [Tm, I_eff] = stepper_drive4_fcn(theta_cmd, theta, omega, P)
%STEPPER_DRIVE4_FCN  TMC2209 current-regulated microstepping + NEMA 17 torque (5 axes).
%   T = Km * I * sin(Nr*(theta_cmd - theta)); the available phase current falls
%   at speed (back-EMF + inductance vs. supply), so over-driven moves lose steps.
%#codegen
w     = abs(omega);
I_av  = max(0, P.Vs - P.Km.*w) ./ sqrt(P.Rph.^2 + (P.Nr*w.*P.Lph).^2);
I_eff = min(P.I_pk, I_av);
Tm    = P.Km .* I_eff .* sin(P.Nr*(theta_cmd - theta));
end
