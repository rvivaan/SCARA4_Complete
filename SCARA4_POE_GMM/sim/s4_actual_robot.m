function A = s4_actual_robot(S)
%S4_ACTUAL_ROBOT  Create the simulated "real" SCARA4: nominal geometry plus random
%   geometric errors (axis tilt/position, joint scale, tool pose, homing offsets) and
%   joint-dependent non-geometric errors (sag, structural tilt, pulley eccentricity,
%   lead-screw wobble, backlash). Use A.fk(q) or A.fk(q, approachDir).
R = S.R; E = S.E; d = pi/180; ez = [0; 0; 1];
nom = s4_nominal_model(R);
pts = {R.pJ1, [], R.pJ2, R.pJ3};
XI = zeros(6, 4);
for i = 1:4
    w = tiltAxis(ez, E.axisTiltDeg(i)*d);
    if R.types(i) == 'P'
        XI(:,i) = [zeros(3,1); w*E.scale(i)];
    else
        p = pts{i} + [E.axisPosSigma*randn(2,1); 0];
        XI(:,i) = [w; -cross(w, p)]*E.scale(i);
    end
end
M = s4_exp([E.toolRotSigmaDeg*d*randn(3,1); E.toolPosSigma*randn(3,1)])*nom.M;
A = struct('XI', XI, 'M', M, 'offset', E.jointOffset, 'E', E, 'R', R, 'nom', nom);
A.fk = @(varargin) s4_actual_fk(A, varargin{:});
end
function w = tiltAxis(w0, ang)
a = randn(3,1); a = a - (a'*w0)*w0; a = a/norm(a);
T = s4_exp([a*ang; 0; 0; 0]); w = T(1:3,1:3)*w0;
end
