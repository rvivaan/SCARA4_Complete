function cfg = s4_capture_config()
%S4_CAPTURE_CONFIG  Configuration for real-robot calibration capture tools.
%   Replace TODO entries before connecting to hardware.

here = fileparts(mfilename('fullpath'));
repoRoot = fileparts(fileparts(here));

cfg = struct();
cfg.port = 'TODO_COM';               % e.g. 'COM5' on Windows or '/dev/ttyACM0'
cfg.baud = 115200;                   % firmware console UART baud
cfg.timeout_s = 10.0;                % serial reply timeout [s]

% Same-direction approach before recording (to keep backlash constant)
cfg.approach_offset_deg = 0.5;       % J1/J2 approach pre-offset [deg] (TODO: tune)
cfg.approach_offset_mm  = 2.0;       % Z / Cartesian approach offset [mm]
cfg.approach_dir = [-1, -1, -1, 0];  % sign of pre-offset per axis [J1 Z J2 J3]
cfg.speed_scale  = 0.4;              % firmware SPEED scale during calibration (0.1..1)

% Camera capture settings (for s4_camera_capture)
cfg.camera_name   = '';              % '' = first detected USB webcam, or exact name
cfg.focus_z_mm    = NaN;             % TODO: Z joint position [mm] for sharp focus on plate
cfg.mm_per_px     = NaN;             % TODO: calibrated pixel scale [mm/pixel]
cfg.exposure      = -6;              % TODO: fixed manual exposure value
cfg.white_balance = 4500;            % TODO: fixed manual white balance [K]
cfg.dot_thresh    = 0.35;            % dark-dot intensity threshold in [0, 1]
cfg.min_dot_px    = 20;              % minimum blob area [pixels]

% File paths
cfg.points_csv     = fullfile(repoRoot, 'cad', 'calibration_fixtures', 'points.csv');
cfg.tip_params_csv = fullfile(repoRoot, 'cad', 'calibration_fixtures', 'tip_params.csv');
cfg.out_csv        = fullfile(repoRoot, 'data', 'measurements', 'captured_single_point.csv');
end
