function ok = run_all_tests()
%RUN_ALL_TESTS  Master test runner for SCARA4_Complete.
%   1. Runs calibration/tests/s4_test_all.m (3-marker POE-P-GMM math tests)
%   2. Runs calibration/tests/s4_test_single_point.m (single-point calibration)
%   3. Checks parameter consistency across ctrl, mb, calibration, and firmware
%   4. Parse/syntax smoke test (mtree + checkcode) across MATLAB scripts

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
if exist('scara4_paths', 'file') ~= 2 && isfile(fullfile(root, 'setup_paths.m'))
    addpath(root);
    setup_paths();
end

ok = true;

fprintf('================ 1) 3-MARKER CALIBRATION SELF-TESTS ================\n');
ok1 = s4_test_all();
ok = ok && ok1;

fprintf('================ 2) SINGLE-POINT CALIBRATION TEST ================\n');
ok2 = s4_test_single_point();
ok = ok && ok2;

fprintf('================ 3) PARAMETER CONSISTENCY CHECK ==================\n');
ok3 = check_parameter_consistency(root);
ok = ok && ok3;

fprintf('\n================ 4) MATLAB PARSE SMOKE TEST ======================\n');
ok4 = check_syntax_all(root);
ok = ok && ok4;

fprintf('\n================ 5) CALIBRATION PLATE FK & CSV CHECK =============\n');
ok5 = check_calib_plate_csv();
ok = ok && ok5;

fprintf('\n================ SUMMARY =========================================\n');
fprintf('  s4_test_all            : %s\n', pf(ok1));
fprintf('  s4_test_single_point   : %s\n', pf(ok2));
fprintf('  parameter consistency  : %s\n', pf(ok3));
fprintf('  syntax smoke test      : %s\n', pf(ok4));
fprintf('  calib plate FK & CSV   : %s\n', pf(ok5));
fprintf('  OVERALL                : %s\n', pf(ok));
end

function s = pf(tf)
if tf, s = 'PASS'; else, s = 'FAIL'; end
end

function ok = check_parameter_consistency(root)
Pc = scara4_ctrl_params();
Pm = scara4_mb_params();
S  = s4_params();
CT = S.CT;
Fw = parse_s4_config(fullfile(root, 'firmware', 'include', 's4_config.h'));

ok = true;
fprintf('%-16s %-20s %-20s %-20s %-20s %s\n', ...
    'Parameter', 'ctrl_params', 'mb_params', 's4_params', 's4_config.h', 'Status');
fprintf('%s\n', repmat('-', 1, 108));

checks = {
    'KP',          Pc.KP,          Pm.KP,          CT.KP,          Fw.KP
    'KI',          Pc.KI,          Pm.KI,          CT.KI,          Fw.KI
    'LEAD_MAX_FS', Pc.LEAD_MAX_FS, Pm.LEAD_MAX_FS, CT.LEAD_MAX_FS, Fw.LEAD_MAX_FS
    'VEL_FILT',    Pc.VEL_FILT,    Pm.VEL_FILT,    CT.VEL_FILT,    Fw.VEL_FILT
    'F_CTRL',      Pc.F_CTRL,      Pm.F_CTRL,      CT.F_CTRL,      Fw.F_CTRL
    'N',           Pc.N,           Pm.N,           CT.N,           Fw.GEAR
    'LEAD',        Pc.LEAD,        Pm.LEAD,        CT.LEAD,        NaN
    'ETA',         Pc.ETA,         Pm.ETA,         CT.ETA,         NaN
    'I_RUN',       Pc.I_RUN,       Pm.I_RUN,       CT.I_RUN,       Fw.IRUN_A
    'I_HOLD',      Pc.I_HOLD,      Pm.I_HOLD,      CT.I_HOLD,      Fw.IHOLD_A
    'VMAX',        Pc.VMAX,        Pm.VMAX,        CT.VMAX,        Fw.VMAX
    'AMAX',        Pc.AMAX,        Pm.AMAX,        CT.AMAX,        Fw.AMAX
    'Q0',          Pc.Q0,          Pm.Q0,          CT.Q0,          NaN
    'L1',          Pc.L1,          Pm.L1,          S.R.L1,         NaN
    'L2',          Pc.L2,          Pm.L2,          S.R.L2,         NaN
    'USTEP',       Pc.USTEP,       Pm.USTEP,       CT.USTEP,       Fw.USTEP
    'FULLSTEPS',   Pc.FULLSTEPS,   Pm.FULLSTEPS,   CT.FULLSTEPS,   Fw.FULLSTEPS
    'ROTOR_TEETH', Pc.ROTOR_TEETH, Pm.ROTOR_TEETH, CT.ROTOR_TEETH, Fw.ROTOR_TEETH
    'F_STEP_MAX',  Pc.F_STEP_MAX,  Pm.F_STEP_MAX,  CT.F_STEP_MAX,  Fw.F_STEP_MAX
    'ENC_BITS',    Pc.ENC_BITS,    Pm.ENC_BITS,    CT.ENC_BITS,    Fw.ENC_BITS
    'T_HOLD',      Pc.T_HOLD,      Pm.T_HOLD,      CT.T_HOLD,      NaN
    'I_RATED',     Pc.I_RATED,     Pm.I_RATED,     CT.I_RATED,     NaN
    'R_PH',        Pc.R_PH,        Pm.R_PH,        CT.R_PH,        NaN
    'L_PH',        Pc.L_PH,        Pm.L_PH,        CT.L_PH,        NaN
    'J_ROTOR',     Pc.J_ROTOR,     Pm.J_ROTOR,     CT.J_ROTOR,     NaN
    'T_DETENT',    Pc.T_DETENT,    Pm.T_DETENT,    CT.T_DETENT,    NaN
    'D_MOT',       Pc.D_MOT,       Pm.D_MOT,       CT.D_MOT,       NaN
    'V_SUPPLY',    Pc.V_SUPPLY,    Pm.V_SUPPLY,    CT.V_SUPPLY,    NaN
    'TC_J',        Pc.TC_J,        Pm.TC_J,        CT.TC_J,        NaN
    'B_J',         Pc.B_J,         Pm.B_J,         CT.B_J,         NaN
    'TC_MOT',      Pc.TC_MOT,      Pm.TC_MOT,      CT.TC_MOT,      NaN
    'BACKLASH',    Pc.BACKLASH,    Pm.BACKLASH,    CT.BACKLASH,    NaN
    'K_TRANS',     Pc.K_TRANS,     Pm.K_TRANS,     CT.K_TRANS,     NaN
    'ZETA_TRANS',  Pc.ZETA_TRANS,  Pm.ZETA_TRANS,  CT.ZETA_TRANS,  NaN
};

for i = 1:size(checks, 1)
    nm = checks{i,1};
    vals = checks(i, 2:5);
    nonNan = vals(~cellfun(@(x) isscalar(x) && isnan(x), vals));
    ref = nonNan{1};
    match = true;
    for k = 2:numel(nonNan)
        v = nonNan{k};
        tol = 1e-5 * max(1, max(abs(ref(:))));
        if ~isequal(size(v), size(ref)) || max(abs(v(:) - ref(:))) > tol
            match = false;
        end
    end
    st = 'PASS'; if ~match, st = 'FAIL'; ok = false; end
    fprintf('%-16s %-20s %-20s %-20s %-20s %s\n', ...
        nm, fmtv(vals{1}), fmtv(vals{2}), fmtv(vals{3}), fmtv(vals{4}), st);
end

fprintf('\nDocumented audit mismatches (not errors; see AUDIT.md Section 6):\n');
fprintf('  [INFO/AUDIT] V_SMOOTH(2): mb_params=%.1e vs ctrl/s4_params=%.1e\n', Pm.V_SMOOTH(2), Pc.V_SMOOTH(2));
fprintf('  [INFO/AUDIT] DT_SIM: s4_params=%.1e vs ctrl/mb_rotor=2.5e-5 (F_STEP_ISR=40kHz)\n', CT.DT_SIM);
fprintf('  [INFO/AUDIT] J_LOAD(1,3): mb_params=[%.4f %.4f] vs ctrl/s4_params=[NaN %.5f]\n', Pm.J_LOAD(1), Pm.J_LOAD(3), Pc.J_LOAD(3));
fprintf('  [INFO/AUDIT] QLIM_USER: mb_params vs s4_params R.qlimUser differ\n');
fprintf('  [INFO/AUDIT] HOLD_DELAY=0.5s vs S4_TMC_TPOWERDOWN=%d (~0.44s)\n', Fw.TPOWERDOWN);
end

function s = fmtv(v)
if isscalar(v) && isnan(v), s = '-'; return; end
if isscalar(v), s = sprintf('%.4g', v);
else, s = ['[' strjoin(arrayfun(@(x) sprintf('%.4g', x), v, 'UniformOutput', false), ' ') ']'];
end
if numel(s) > 19, s = [s(1:16) '...']; end
end

function Fw = parse_s4_config(hdr)
txt = fileread(hdr);
Fw = struct();
Fw.F_CTRL      = get_def(txt, 'S4_F_CTRL');
Fw.USTEP       = get_def(txt, 'S4_USTEP');
Fw.FULLSTEPS   = get_def(txt, 'S4_FULLSTEPS');
Fw.ROTOR_TEETH = get_def(txt, 'S4_ROTOR_TEETH');
Fw.F_STEP_MAX  = get_def(txt, 'S4_F_STEP_MAX');
Fw.ENC_BITS    = get_def(txt, 'S4_ENC_BITS');
Fw.LEAD_MAX_FS = get_def(txt, 'S4_LEAD_MAX_FS');
Fw.VEL_FILT    = get_def(txt, 'S4_VEL_FILT');
Fw.TPOWERDOWN  = get_def(txt, 'S4_TMC_TPOWERDOWN');
Fw.GEAR        = get_arr(txt, 'S4_GEAR');
Fw.KP          = get_arr(txt, 'S4_KP');
Fw.KI          = get_arr(txt, 'S4_KI');
Fw.VMAX        = get_arr(txt, 'S4_VMAX');
Fw.AMAX        = get_arr(txt, 'S4_AMAX');
Fw.IRUN_A      = get_arr(txt, 'S4_IRUN_A');
Fw.IHOLD_A     = get_arr(txt, 'S4_IHOLD_A');
end

function val = get_def(txt, sym)
tok = regexp(txt, ['#define\s+' sym '\s+([0-9eE\.\+\-]+)f?'], 'tokens', 'once');
if isempty(tok), error('Missing #define %s in s4_config.h', sym); end
val = str2double(tok{1});
end

function arr = get_arr(txt, sym)
tok = regexp(txt, [sym '\[[^\]]*\]\s*=\s*\{([^\}]+)\}'], 'tokens', 'once');
if isempty(tok), error('Missing array %s in s4_config.h', sym); end
parts = strsplit(tok{1}, ',');
arr = cellfun(@(p) str2double(regexprep(strtrim(p), 'f$', '')), parts);
end

function ok = check_syntax_all(root)
folders = {root, fullfile(root, 'sim'), fullfile(root, 'calibration'), ...
           fullfile(root, 'tools'), fullfile(root, 'tests')};
files = {};
for k = 1:numel(folders)
    if k == 1
        d = dir(fullfile(folders{k}, '*.m'));
    else
        d = dir(fullfile(folders{k}, '**', '*.m'));
    end
    for j = 1:numel(d)
        files{end+1} = fullfile(d(j).folder, d(j).name); %#ok<AGROW>
    end
end
files = unique(files, 'stable');

ok = true;
badCount = 0;
for k = 1:numel(files)
    f = files{k};
    T = mtree(f, '-file');
    errs = T.mtfind('Kind', 'ERR');
    if ~isempty(errs)
        ok = false; badCount = badCount + 1;
        fprintf('  [FAIL] mtree parse error in %s\n', f);
        continue
    end
    cc = checkcode(f, '-id');
    for j = 1:numel(cc)
        if any(strcmp(cc(j).id, {'SYNER', 'INVAL', 'PARSE'}))
            ok = false; badCount = badCount + 1;
            fprintf('  [FAIL] checkcode %s in %s:%d: %s\n', cc(j).id, f, cc(j).line, cc(j).message);
        end
    end
end
fprintf('  Checked %d .m files: %d syntax error(s).\n', numel(files), badCount);
end

function ok = check_calib_plate_csv()
paths = scara4_paths();
[pts, tipParams] = s4_read_plate_points(paths.calibPointsCsv, paths.calibTipParamsCsv);
nTrain = sum(arrayfun(@(p) strcmpi(p.set, 'train'), pts));
nTest  = sum(arrayfun(@(p) strcmpi(p.set, 'test'), pts));

S = s4_params();
S.R.tipZ = tipParams.tip_z_home_mm * 1e-3;
nom = s4_nominal_model(S.R);
d = pi/180;
maxXY = 0; maxZ = 0;
for k = 1:numel(pts)
    qn = pts(k).q_nom_deg_mm;
    g = s4_fk(nom.XI, nom.M, [qn(1)*d, qn(2)*1e-3, qn(3)*d, qn(4)*d]);
    maxXY = max(maxXY, hypot(g(1,4)*1e3 - pts(k).x, g(2,4)*1e3 - pts(k).y));
    maxZ  = max(maxZ, abs(g(3,4)*1e3 - pts(k).z));
end
% config.yaml rounds q1_home/q2_home/L1/L2 to 3 decimals vs 6-digit pJ2/pJ3 (~2.1 um diff)
ok = (nTrain == 150) && (nTest == 50) && (maxXY < 1e-2) && (maxZ < 1e-3);
fprintf('  Points loaded: %d train, %d test | max FK diff: XY=%.2e mm, Z=%.2e mm -> %s\n', ...
    nTrain, nTest, maxXY, maxZ, pf(ok));
end
