function s4_jog_record(pointsCsv, outCsv, cfg)
%S4_JOG_RECORD  Keyboard jog and single-point calibration logger for the V-bit pointer.
%   Reads target points from tools/calib_cad/points.csv (point_id,x_mm,y_mm,z_mm,set).
%
%   Keys:
%     Left / Right : jog J1 (- / +)
%     Up   / Down  : jog J2 (+ / -)
%     PageUp / Down: jog Z  (+ / -)
%     1 / 2 / 3 / 4: step size (0.1 / 0.5 / 2.0 / 10.0 deg or mm)
%     a            : approach pre-offset then final target from same direction (2 mm)
%     Space or r   : query POSE and save point_id + target + encoder pose to CSV
%     n / p        : next / previous target point
%     q            : close and quit

if nargin < 3 || isempty(cfg), cfg = s4_capture_config(); end
if nargin >= 1 && ~isempty(pointsCsv), cfg.points_csv = pointsCsv; end
if nargin >= 2 && ~isempty(outCsv),    cfg.out_csv    = outCsv;    end
if ~isfile(cfg.points_csv)
    error('s4_jog_record:noPoints', 'Points file not found: %s', cfg.points_csv);
end

pts = read_points(cfg.points_csv);
ser = s4_serial(cfg);
cleanupSer = onCleanup(@() delete(ser)); %#ok<NASGU>
ser.send(sprintf('SPEED %.2f', cfg.speed_scale));

ensure_csv_header(cfg.out_csv);

steps = [0.1, 0.5, 2.0, 10.0];
st = struct('idx', 1, 'stepIdx', 2, 'q', ser.getPose(), 'busy', false);

fig = figure('Name', 'SCARA4 Pointer Jog & Record', 'Color', 'w', ...
    'MenuBar', 'none', 'NumberTitle', 'off', 'KeyPressFcn', @onKey);
ax = axes(fig, 'Visible', 'off'); %#ok<LAXES>
txt = text(ax, 0.05, 0.5, '', 'FontName', 'FixedWidth', 'FontSize', 11, ...
    'VerticalAlignment', 'middle');
refreshUI();

uiwait(fig);

    function onKey(~, evt)
        if st.busy, return; end
        st.busy = true;
        try
            k = evt.Key;
            stepVal = steps(st.stepIdx);
            dq = zeros(1,4);
            switch k
                case 'leftarrow',  dq(1) = -stepVal;
                case 'rightarrow', dq(1) = +stepVal;
                case 'uparrow',    dq(3) = +stepVal;
                case 'downarrow',  dq(3) = -stepVal;
                case 'pageup',     dq(2) = +stepVal;
                case 'pagedown',   dq(2) = -stepVal;
                case {'1','2','3','4'}, st.stepIdx = str2double(k);
                case 'a'
                    % Approach current pose from the fixed approach direction (2 mm Z + J1/J2 offset)
                    qNow = ser.getPose();
                    qPre = qNow + [cfg.approach_dir(1)*cfg.approach_offset_deg, ...
                                   cfg.approach_dir(2)*cfg.approach_offset_mm, ...
                                   cfg.approach_dir(3)*cfg.approach_offset_deg, 0];
                    ser.send(sprintf('MOVEJ %.4f %.4f %.4f %.4f', qPre));
                    ser.waitIdle();
                    ser.send(sprintf('MOVEJ %.4f %.4f %.4f %.4f', qNow));
                    ser.waitIdle();
                    st.q = ser.getPose();
                case {'space', 'return', 'r'}
                    % Record encoder POSE + plate target into single-point CSV
                    st.q = ser.getPose();
                    pt = pts(st.idx);
                    fid = fopen(cfg.out_csv, 'a');
                    fprintf(fid, '%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%s,%s\n', ...
                        st.q(1), st.q(2), st.q(3), st.q(4), pt.x, pt.y, pt.z, pt.id, pt.set);
                    fclose(fid);
                    fprintf('Saved %s (%s) at POSE [%.4f, %.4f, %.4f, %.4f]\n', ...
                        pt.id, pt.set, st.q(1), st.q(2), st.q(3), st.q(4));
                    if st.idx < numel(pts), st.idx = st.idx + 1; end
                case 'n'
                    st.idx = min(numel(pts), st.idx + 1);
                case 'p'
                    st.idx = max(1, st.idx - 1);
                case 'q'
                    close(fig);
                    st.busy = false;
                    return
            end
            if any(dq ~= 0)
                qCmd = st.q + dq;
                [ok, rep] = ser.send(sprintf('MOVEJ %.4f %.4f %.4f %.4f', qCmd));
                if ok
                    ser.waitIdle();
                    st.q = ser.getPose();
                else
                    warning('s4_jog_record:move', 'MOVEJ rejected: %s', rep);
                end
            end
            refreshUI();
        catch err
            warning('s4_jog_record:err', '%s', err.message);
        end
        st.busy = false;
    end

    function refreshUI()
        if ~isvalid(fig), return; end
        pt = pts(st.idx);
        txt.String = sprintf([ ...
            'Target %d / %d : %s (%s)\n' ...
            'Plate target  : X=%.2f mm, Y=%.2f mm, Z=%.2f mm\n' ...
            'Current POSE  : J1=%.3f deg, Z=%.3f mm, J2=%.3f deg, J3=%.3f deg\n' ...
            'Step size     : %.1f deg/mm  [keys 1..4]\n\n' ...
            'Arrows = J1/J2 | PgUp/PgDn = Z | a = 2mm same-dir approach\n' ...
            'Space/r = record POSE | n/p = next/prev target | q = quit'], ...
            st.idx, numel(pts), pt.id, pt.set, pt.x, pt.y, pt.z, ...
            st.q(1), st.q(2), st.q(3), st.q(4), steps(st.stepIdx));
        drawnow;
    end
end

function pts = read_points(fn)
T = readtable(fn, 'TextType', 'string');
pts = struct('id', {}, 'x', {}, 'y', {}, 'z', {}, 'set', {});
for k = 1:height(T)
    pts(k).id  = char(T.point_id(k));
    pts(k).x   = double(T.x_mm(k));
    pts(k).y   = double(T.y_mm(k));
    pts(k).z   = double(T.z_mm(k));
    pts(k).set = char(T.set(k));
end
end

function ensure_csv_header(fn)
[d, ~] = fileparts(fn);
if ~isempty(d) && ~isfolder(d), mkdir(d); end
if ~isfile(fn)
    fid = fopen(fn, 'w');
    fprintf(fid, 'q1_deg,z_mm,q2_deg,q3_deg,x_mm,y_mm,z_mm,point_id,set\n');
    fclose(fid);
end
end
