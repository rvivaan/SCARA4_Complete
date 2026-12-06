function outCsv = s4_camera_capture(pointsCsv, outCsv, cfg)
%S4_CAMERA_CAPTURE  Automated webcam dot capture for single-point calibration.
%   Reads target points from tools/calib_cad/points.csv (point_id,x_mm,y_mm,z_mm,set).
%   For each point:
%     1. Computes nominal joint angles with s4_ik_nominal.
%     2. Performs a same-direction approach (2 mm / pre-offset) via MOVEJ, then
%        moves Z to the configured focus height.
%     3. Takes a webcam snapshot with FIXED manual exposure & white balance.
%     4. Detects the dark filled dot (threshold + regionprops or centroid fallback).
%     5. Converts pixel offset to mm, rotates by model tool yaw, queries POSE,
%        and writes a single-point CSV row.

if nargin < 3 || isempty(cfg), cfg = s4_capture_config(); end
if nargin >= 1 && ~isempty(pointsCsv), cfg.points_csv = pointsCsv; end
if nargin >= 2 && ~isempty(outCsv),    cfg.out_csv    = outCsv;    end
if ~isfile(cfg.points_csv)
    error('s4_camera_capture:noPoints', 'Points file not found: %s', cfg.points_csv);
end
if ~isfinite(cfg.focus_z_mm) || ~isfinite(cfg.mm_per_px)
    error('s4_camera_capture:todo', 'Set focus_z_mm and mm_per_px in s4_capture_config.m first.');
end

S = s4_params();
nom = s4_nominal_model(S.R);
pts = read_points(cfg.points_csv);

ser = s4_serial(cfg);
cleanupSer = onCleanup(@() delete(ser)); %#ok<NASGU>
ser.send(sprintf('SPEED %.2f', cfg.speed_scale));

if isempty(cfg.camera_name)
    cam = webcam();
else
    cam = webcam(cfg.camera_name);
end
cleanupCam = onCleanup(@() clear('cam')); %#ok<NASGU>

% Lock manual exposure and white balance (required; never leave on auto)
lock_camera_property(cam, 'ExposureMode', 'manual');
lock_camera_property(cam, 'Exposure', cfg.exposure);
lock_camera_property(cam, 'WhiteBalanceMode', 'manual');
lock_camera_property(cam, 'WhiteBalance', cfg.white_balance);

[dOut, ~] = fileparts(cfg.out_csv);
if ~isempty(dOut) && ~isfolder(dOut), mkdir(dOut); end
fid = fopen(cfg.out_csv, 'w');
cleanupFid = onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid, 'q1_deg,z_mm,q2_deg,q3_deg,x_mm,y_mm,z_mm,point_id,set\n');

r2d = 180/pi;
for k = 1:numel(pts)
    pt = pts(k);
    pNom = [pt.x; pt.y; pt.z] * 1e-3;
    [qNom, ikOk] = s4_ik_nominal(S.R, pNom, S.R.yaw0);
    if ~ikOk
        warning('s4_camera_capture:ik', 'Skipping unreachable point %s.', pt.id);
        continue
    end
    qTgt = [qNom(1)*r2d, cfg.focus_z_mm, qNom(3)*r2d, qNom(4)*r2d];

    % Same-direction pre-approach before final pose
    qPre = qTgt + [cfg.approach_dir(1)*cfg.approach_offset_deg, ...
                   cfg.approach_dir(2)*cfg.approach_offset_mm, ...
                   cfg.approach_dir(3)*cfg.approach_offset_deg, 0];
    ser.send(sprintf('MOVEJ %.4f %.4f %.4f %.4f', qPre));
    ser.waitIdle();
    ser.send(sprintf('MOVEJ %.4f %.4f %.4f %.4f', qTgt));
    ser.waitIdle();
    pause(0.15);

    img = snapshot(cam);
    [dx_px, dy_px] = detect_dark_dot(img, cfg.dot_thresh, cfg.min_dot_px);

    % Rotate camera-frame offset (mm) into base frame using model tool yaw
    qPose = ser.getPose();
    qRad = [qPose(1)/r2d, qPose(2)*1e-3, qPose(3)/r2d, qPose(4)/r2d];
    g = s4_fk(nom.XI, nom.M, qRad);
    yaw = atan2(g(2,1), g(1,1));
    dCam_mm = [dx_px; dy_px] * cfg.mm_per_px;
    dBase_mm = [cos(yaw) -sin(yaw); sin(yaw) cos(yaw)] * dCam_mm;

    xMeas = pt.x + dBase_mm(1);
    yMeas = pt.y + dBase_mm(2);
    zMeas = pt.z;
    fprintf(fid, '%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%s,%s\n', ...
        qPose(1), qPose(2), qPose(3), qPose(4), xMeas, yMeas, zMeas, pt.id, pt.set);
end
outCsv = cfg.out_csv;
fprintf('Camera capture complete: %s\n', outCsv);
end

function lock_camera_property(cam, prop, val)
if isprop(cam, prop)
    set(cam, prop, val);
else
    error('s4_camera_capture:camProp', ...
        'Webcam does not expose "%s"; cannot guarantee fixed exposure/white balance.', prop);
end
end

function [dx_px, dy_px] = detect_dark_dot(img, thresh, minArea)
if size(img, 3) == 3
    gray = 0.2989*double(img(:,:,1)) + 0.5870*double(img(:,:,2)) + 0.1140*double(img(:,:,3));
else
    gray = double(img);
end
if max(gray(:)) > 1, gray = gray / 255.0; end
bw = gray < thresh;
[H, W] = size(bw);

if exist('regionprops', 'file') == 2
    st = regionprops(bw, 'Area', 'Centroid');
    if isempty(st), error('s4_camera_capture:noDot', 'No dark dot detected.'); end
    areas = [st.Area];
    valid = find(areas >= minArea);
    if isempty(valid), [~, idx] = max(areas);
    else
        % Pick blob closest to image centre among valid candidates
        c0 = [W/2, H/2];
        cents = vertcat(st(valid).Centroid);
        [~, j] = min(sum((cents - c0).^2, 2));
        idx = valid(j);
    end
    cx = st(idx).Centroid(1);
    cy = st(idx).Centroid(2);
else
    [rr, cc] = find(bw);
    if numel(rr) < minArea
        error('s4_camera_capture:noDot', 'Dark dot region too small (%d px).', numel(rr));
    end
    cx = mean(cc);
    cy = mean(rr);
end
dx_px = cx - W/2;
dy_px = -(cy - H/2);                   % image +y down -> +y up in camera frame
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
