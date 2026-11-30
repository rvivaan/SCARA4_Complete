function G = cad_mass_model(verbose)
%CAD_MASS_MODEL  Group mass properties of the 4-DOF SCARA from the SolidWorks CAD.
%   Starts from the per-group values computed by the Antigravity agent
%   (SolidWorks volumes; printed PLA at 0.62 g/cm^3 = 1.24 x 50 % effective fill;
%   steel 7.85, bearings 7.80; motors at datasheet mass) and applies:
%     1. ALL GT2 pulleys are 3D printed (the agent had used aluminium 2.70 g/cm^3).
%     2. Pulleys/belts moved to the group they physically move with:
%          92T J2 pulley z_carriage -> link2, 90T J3 pulley link2 -> tool,
%          J2 belts link2 -> z_carriage.
%     3. Parts deleted with the fasteners added back as estimates:
%          lead-screw nut 18 g (z_carriage), micro switch-3 2 g (link2).
%   Pulleys are treated as disks on their axis (r = pitch radius).
%   Units: g, mm, g*mm^2, assembly frame (+Z up).
%   When you WEIGH parts, edit G0 or add a correction row
%   {group, delta_mass_g, [x y], delta_Izz_own_g_mm2, note}.
if nargin < 1, verbose = true; end

G0 = { 'base',       1111.03, [ -20.312,   8.268],  6278524.53
       'column',     1789.89, [  50.277,   2.347],  3221951.17
       'z_carriage', 1092.61, [ 127.370,  25.481], 12789100.73
       'link2',       639.51, [ 320.621,  17.300],  3321752.71
       'tool',        218.24, [ 366.728, -13.199],   243138.90 };

J1 = [42.5 0];  J2 = [260.867 65.575];  J3 = [367.631 -19.476];
C = {};
C = swap(C, 'column',     'column',     37.500, J1,                 35.0, 'GT2 110T J1 pulley');
C = swap(C, 'base',       'base',       19.228, [-36.5 0],          25.5, 'GT2 22/80T idler');
C = swap(C, 'z_carriage', 'z_carriage', 19.295, [174.669 39.69],    25.5, 'GT2 23/80T idler');
C = swap(C, 'z_carriage', 'link2',      22.137, J2,                 29.3, 'GT2 92T J2 pulley (regroup)');
C = swap(C, 'link2',      'tool',       24.599, J3,                 28.6, 'GT2 90T J3 pulley (regroup)');
C = swap(C, 'base',       'base',        1.809, [-69.257 32.295],    8.0, 'GT2 motor pulley J1');
C = swap(C, 'z_carriage', 'z_carriage',  1.809, [32.923 -2.876],     8.0, 'GT2 motor pulley J2');
C = swap(C, 'link2',      'link2',       1.809, [256.174 69.313],    8.0, 'GT2 motor pulley J3');
C(end+1,:) = {'link2',      -1.74, [217.77 52.63], 0, 'Belt 300mm -> z_carriage'};
C(end+1,:) = {'z_carriage',  1.74, [217.77 52.63], 0, 'Belt 300mm (from link2)'};
C(end+1,:) = {'link2',      -2.31, [103.80 18.41], 0, 'Belt 400mm -> z_carriage'};
C(end+1,:) = {'z_carriage',  2.31, [103.80 18.41], 0, 'Belt 400mm (from link2)'};
C(end+1,:) = {'z_carriage', 18.0,  [74.106 9.491], 0, 'Lead-screw nut (ESTIMATE, deleted in CAD)'};
C(end+1,:) = {'link2',       2.0,  [327.465 0.305], 0, 'Micro switch-3 (ESTIMATE, deleted in CAD)'};

G = struct();
for g = 1:size(G0,1)
    name = G0{g,1};  m = G0{g,2};  c = G0{g,3};  I = G0{g,4};
    F = m*c;  S = I + m*(c*c.');
    for k = 1:size(C,1)
        if ~strcmp(C{k,1}, name), continue; end
        dm = C{k,2};  p = C{k,3};
        m = m + dm;  F = F + dm*p;  S = S + dm*(p*p.') + C{k,4};
    end
    c = F/m;
    G.(name) = struct('m', m, 'c', c, 'Izz', S - m*(c*c.'));
end
G.corrections = C;  G.J1 = J1;  G.J2 = J2;  G.J3 = J3;

if verbose
    fprintf('\nCAD mass model (corrected): mass [g], CoM [mm], Izz about CoM [g mm^2]\n');
    for g = 1:size(G0,1)
        s = G.(G0{g,1});
        fprintf('  %-11s %8.1f g   CoM (%8.2f, %8.2f)   Izz %12.0f\n', G0{g,1}, s.m, s.c(1), s.c(2), s.Izz);
    end
    fprintf('  Z-axis moving mass: %.1f g\n', G.z_carriage.m + G.link2.m + G.tool.m);
end
end

function C = swap(C, gOld, gNew, vol_cm3, xy, r, note)
mo = vol_cm3*2.70;  mn = vol_cm3*0.62;
C(end+1,:) = {gOld, -mo, xy, -0.5*mo*r^2, [note ' (remove Al)']};
C(end+1,:) = {gNew,  mn, xy,  0.5*mn*r^2, [note ' (add printed)']};
end
