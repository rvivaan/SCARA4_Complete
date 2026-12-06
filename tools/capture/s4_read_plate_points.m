function [pts, tipParams] = s4_read_plate_points(pointsCsv, tipParamsCsv)
%S4_READ_PLATE_POINTS  Read target points from points.csv and heights from tip_params.csv.
%   Supports both:
%     1) calib_cad schema : id,set,x_world_mm,y_world_mm,q1_deg,z_mm,q2_deg,q3_deg
%     2) simple schema    : point_id,x_mm,y_mm,z_mm,set
%
%   Returns struct array pts with fields:
%     id, set, x, y, z (world mm), q_nom_deg_mm ([q1_deg, z_contact_mm, q2_deg, q3_deg])
%   and tipParams struct (from tip_params.csv, or defaults -30.0 / -70.967 / 40.967 mm).

if nargin < 1 || isempty(pointsCsv)
    if exist('scara4_paths', 'file') == 2
        pointsCsv = scara4_paths().calibPointsCsv;
    else
        error('s4_read_plate_points:noPath', 'Provide pointsCsv.');
    end
end
if nargin < 2 || isempty(tipParamsCsv)
    cand = fullfile(fileparts(pointsCsv), 'tip_params.csv');
    if isfile(cand), tipParamsCsv = cand; else, tipParamsCsv = ''; end
end

tipParams = struct('plate_top_z_mm', -30.0, 'z_joint_contact_mm', -70.967, 'tip_z_home_mm', 40.967);
if ~isempty(tipParamsCsv) && isfile(tipParamsCsv)
    Tt = readtable(tipParamsCsv, 'TextType', 'string');
    for k = 1:height(Tt)
        nm = char(Tt.parameter(k));
        tipParams.(nm) = double(Tt.value_mm(k));
    end
end

T = readtable(pointsCsv, 'TextType', 'string');
vars = T.Properties.VariableNames;
n = height(T);
pts = repmat(struct('id', '', 'set', '', 'x', 0, 'y', 0, 'z', 0, 'q_nom_deg_mm', zeros(1,4)), n, 1);

if all(ismember({'id', 'set', 'x_world_mm', 'y_world_mm'}, vars))
    hasQ = all(ismember({'q1_deg', 'z_mm', 'q2_deg', 'q3_deg'}, vars));
    for k = 1:n
        pts(k).id  = char(T.id(k));
        pts(k).set = char(T.set(k));
        pts(k).x   = double(T.x_world_mm(k));
        pts(k).y   = double(T.y_world_mm(k));
        pts(k).z   = tipParams.plate_top_z_mm;
        if hasQ
            pts(k).q_nom_deg_mm = [double(T.q1_deg(k)), tipParams.z_joint_contact_mm, ...
                                   double(T.q2_deg(k)), double(T.q3_deg(k))];
        end
    end
elseif all(ismember({'point_id', 'x_mm', 'y_mm', 'z_mm', 'set'}, vars))
    for k = 1:n
        pts(k).id  = char(T.point_id(k));
        pts(k).set = char(T.set(k));
        pts(k).x   = double(T.x_mm(k));
        pts(k).y   = double(T.y_mm(k));
        pts(k).z   = double(T.z_mm(k));
    end
else
    error('s4_read_plate_points:schema', 'Unrecognised columns in %s: %s', ...
        pointsCsv, strjoin(vars, ', '));
end
end
