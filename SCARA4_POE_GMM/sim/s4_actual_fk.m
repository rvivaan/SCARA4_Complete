function [g, qTrue] = s4_actual_fk(A, q, dir)
%S4_ACTUAL_FK  True tool pose of the simulated robot for encoder joint values q.
%   dir : approach direction per joint (+1/-1) - selects the side of the backlash.
if nargin < 3 || isempty(dir), dir = ones(1, 4); end
E = A.E; d = pi/180; q = q(:)';
dq = [E.eccAmp(1)*sin(q(1) + E.eccPhase(1)), 0, ...
      E.eccAmp(3)*sin(q(3) + E.eccPhase(3)) + E.ecc2Amp*cos(2*q(3)), 0];
qTrue = q + A.offset + dq + dir.*E.backlash/2;          % joint-side angles
g = s4_fk(A.XI, A.M, qTrue);
% structural compliance: sag and tilt grow with the reach (gravity load)
gn = s4_fk(A.nom.XI, A.nom.M, q);
rv = gn(1:2,4) - A.R.pJ1(1:2); r = norm(rv); u = rv/max(r, 1e-9);
tl = E.tiltFullReachDeg*d*(r/E.reachFull);
g  = s4_exp([-u(2)*tl; u(1)*tl; 0; 0; 0; -E.sagFullReach*(r/E.reachFull)^2])*g;
% lead-screw wobble: periodic in Z, too fine for any smooth model
g(1:2,4) = g(1:2,4) + E.screwWobble*[cos(2*pi*q(2)/E.lead); sin(2*pi*q(2)/E.lead)];
end
