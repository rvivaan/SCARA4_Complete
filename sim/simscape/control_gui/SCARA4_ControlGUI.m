function SCARA4_ControlGUI()
%SCARA4_CONTROLGUI  GUI for testing the SCARA4 control loop on the Simscape
%   Multibody model of the SolidWorks assembly.
%
%   - Enter position commands (joint space or Cartesian tool XY), build a
%     waypoint list, and run the model in CLOSED loop, OPEN loop, or both.
%   - Tune KP, KI, IRUN, IHOLD and the lead limit per run.
%   - Optional collision test to compare step-loss recovery.
%   - Mechanics Explorer shows the 3-D CAD moving.
%
%   First launch builds SCARA4_ctrl.slx automatically (about 30-60 s).

here = fileparts(mfilename('fullpath'));  addpath(here);
repoRoot = fileparts(fileparts(fileparts(here)));
if exist('scara4_paths', 'file') ~= 2 && isfile(fullfile(repoRoot, 'setup_paths.m'))
    addpath(repoRoot); setup_paths();
end
paths = scara4_paths();
MDL = 'SCARA4_ctrl';
P = scara4_mb_params();
d = pi/180;
TAG = {'J1','Z','J2','J3'};  UNIT = {'deg','mm','deg','deg'};
CLR = struct('closed', [0.10 0.40 0.80], 'open', [0.85 0.20 0.10]);
S = struct('wp', zeros(0,4), 'res', struct(), 'tColl', inf);

%% ---------------- Layout ----------------
fig = uifigure('Name', 'SCARA4 control test - Simscape Multibody', 'Position', [40 40 1450 880]);
try, theme(fig, 'light'); catch, end
main = uigridlayout(fig, [1 2]);  main.ColumnWidth = {400, '1x'};

L = uigridlayout(main, [18 2]);  L.Scrollable = 'on';  L.ColumnWidth = {170, '1x'};
L.RowHeight = {22,22,22,22,22,22,22,26,140,22,22,22,22,120,22,24,32,'1x'};
r = 1;
lbl(r, 'POSITION COMMAND', true);  r = r + 1;
lbl(r, 'Command mode');
ddMode = uidropdown(L, 'Items', {'Joint (relative to home)', 'Cartesian tool XY (world)'}, ...
    'ValueChangedFcn', @onMode);  place(ddMode, r, 2);  r = r + 1;
lblE = gobjects(1,4);  edE = gobjects(1,4);
for i = 1:4
    lblE(i) = lbl(r, '');  edE(i) = uieditfield(L, 'numeric', 'Value', 0);  place(edE(i), r, 2);  r = r + 1;
end
lbl(r, 'Elbow (Cartesian only)');
ddElbow = uidropdown(L, 'Items', {'Same as home', 'Opposite'});  place(ddElbow, r, 2);  r = r + 1;
bg = uigridlayout(L, [1 3]);  bg.Padding = [0 0 0 0];  place(bg, r, [1 2]);
uibutton(bg, 'Text', 'Add waypoint', 'ButtonPushedFcn', @onAdd);
uibutton(bg, 'Text', 'Remove last',  'ButtonPushedFcn', @onRemove);
uibutton(bg, 'Text', 'Clear',        'ButtonPushedFcn', @onClear);  r = r + 1;
tbWP = uitable(L, 'ColumnName', {'J1 deg','Zup mm','J2 deg','J3 deg','X mm','Y mm'}, ...
    'RowName', 'numbered', 'Data', zeros(0,6));  place(tbWP, r, [1 2]);  r = r + 1;
lbl(r, 'Speed scale (x VMAX)');
spSpeed = uispinner(L, 'Limits', [0.1 1], 'Step', 0.1, 'Value', 1);  place(spSpeed, r, 2);  r = r + 1;
cbDist = uicheckbox(L, 'Text', 'Collision test on axis');  place(cbDist, r, 1);
ddDistAx = uidropdown(L, 'Items', TAG);  place(ddDistAx, r, 2);  r = r + 1;
lbl(r, 'Collision size [N*m, Z: N]');
edDistMag = uieditfield(L, 'numeric', 'Value', 6);  place(edDistMag, r, 2);  r = r + 1;
lbl(r, 'Collision start [s] (-1 = end)');
edDistT = uieditfield(L, 'numeric', 'Value', -1);  place(edDistT, r, 2);  r = r + 1;
tbG = uitable(L, 'Data', [P.KP' P.KI' P.I_RUN' P.I_HOLD'], ...
    'ColumnName', {'KP 1/s','KI 1/s^2','IRUN A','IHOLD A'}, 'RowName', TAG, ...
    'ColumnEditable', true);  place(tbG, r, [1 2]);  r = r + 1;
lbl(r, 'Lead limit [full steps]');
edLead = uieditfield(L, 'numeric', 'Value', P.LEAD_MAX_FS, 'Limits', [0.1 0.99]);  place(edLead, r, 2);  r = r + 1;
cb3D = uicheckbox(L, 'Text', 'Show 3-D animation', 'Value', true);  place(cb3D, r, 1);
btRb = uibutton(L, 'Text', 'Rebuild model', 'ButtonPushedFcn', @onRebuild);  place(btRb, r, 2);  r = r + 1;
rg = uigridlayout(L, [1 3]);  rg.Padding = [0 0 0 0];  place(rg, r, [1 2]);
btC = uibutton(rg, 'Text', 'Run CLOSED', 'ButtonPushedFcn', @(~,~) onRun({'closed'}));
btO = uibutton(rg, 'Text', 'Run OPEN',   'ButtonPushedFcn', @(~,~) onRun({'open'}));
btB = uibutton(rg, 'Text', 'Compare both', 'FontWeight', 'bold', ...
    'ButtonPushedFcn', @(~,~) onRun({'closed','open'}));  r = r + 1;
taStat = uitextarea(L, 'Editable', 'off', 'Value', {''});  place(taStat, r, [1 2]);

R = uigridlayout(main, [3 1]);  R.RowHeight = {'1x', '1x', 190};
G1 = uigridlayout(R, [2 2]);
axJ = gobjects(1,4);
for a = 1:4
    axJ(a) = uiaxes(G1);  grid(axJ(a), 'on');
    title(axJ(a), [TAG{a} ' joint error (true joint, after backlash)']);
    ylabel(axJ(a), UNIT{a});  xlabel(axJ(a), 't [s]');
end
G2 = uigridlayout(R, [1 2]);
axXY = uiaxes(G2);  grid(axXY, 'on');  title(axXY, 'Tool XY path (top view)');
xlabel(axXY, 'X [mm]');  ylabel(axXY, 'Y [mm]');
axTip = uiaxes(G2);  grid(axTip, 'on');  title(axTip, 'Tool XY error');
xlabel(axTip, 't [s]');  ylabel(axTip, 'mm');
tbRes = uitable(R, 'ColumnName', {'Mode','Axis','Max error','Final error','Unit','Slips','Peak STEP kHz'});

onMode();
say('Ready. Add waypoints, then press Run. Home = exported SolidWorks pose.');
say(sprintf('Home tool XY = (%.1f, %.1f) mm.', fk(zeros(1,4))*1000));
say('Check once: J1 +10 deg in Joint mode should move the tool counter-clockwise (top view).');
say('If not, set P.S_SIGN(1) = -1 in scara4_mb_params.m (affects Cartesian mode only).');

%% ---------------- Callbacks ----------------
    function onMode(~, ~)
        if startsWith(ddMode.Value, 'Joint')
            txt = {'J1 [deg]', 'Z up [mm]', 'J2 [deg]', 'J3 [deg]'};  v = [0 0 0 0];
        else
            txt = {'Tool X [mm]', 'Tool Y [mm]', 'Z up [mm]', 'J3 [deg]'};
            v = [round(fk(zeros(1,4))*1000, 1), 0, 0];
        end
        for k = 1:4, lblE(k).Text = txt{k};  edE(k).Value = v(k); end
    end

    function onAdd(~, ~)
        v = arrayfun(@(h) h.Value, edE);
        if startsWith(ddMode.Value, 'Joint')
            u = v;
        else
            [ok, u13, msg] = ik(v(1), v(2), strcmp(ddElbow.Value, 'Opposite'));
            if ~ok, uialert(fig, msg, 'Unreachable'); return; end
            u = [u13(1), v(3), u13(2), v(4)];
        end
        bad = u < P.QLIM_USER(:,1)' | u > P.QLIM_USER(:,2)';
        if any(bad)
            uialert(fig, sprintf('Outside joint limits (QLIM_USER): %s', strjoin(TAG(bad), ', ')), 'Limit');
            return
        end
        S.wp(end+1, :) = u;  refreshWP();
    end

    function onRemove(~, ~)
        if ~isempty(S.wp), S.wp(end, :) = []; end
        refreshWP();
    end

    function onClear(~, ~)
        S.wp = zeros(0,4);  refreshWP();
    end

    function refreshWP()
        if isempty(S.wp), tbWP.Data = zeros(0,6); return; end
        tbWP.Data = round([S.wp, fk(user2sim(S.wp))*1000], 2);
    end

    function onRebuild(~, ~)
        busy(true);
        try
            if bdIsLoaded(MDL), close_system(MDL, 0); end
            buildModel();
        catch err
            report(err);
        end
        busy(false);
    end

    function onRun(modes)
        if isempty(S.wp)
            uialert(fig, 'Add at least one waypoint first.', 'No command');  return
        end
        busy(true);
        try
            ensureModel();
            Pr = P;  G = tbG.Data;
            Pr.KP = G(:,1)';  Pr.KI = G(:,2)';  Pr.I_RUN = G(:,3)';  Pr.I_HOLD = G(:,4)';
            Pr.LEAD_MAX_FS = edLead.Value;
            tr = scara4_make_traj(Pr, [zeros(1,4); user2sim(S.wp)], spSpeed.Value);
            dist = struct('on', cbDist.Value, 'axis', find(strcmp(TAG, ddDistAx.Value)), ...
                'mag', edDistMag.Value, 't0', edDistT.Value, 'dur', 0.1);
            if dist.t0 < 0, dist.t0 = tr.t(end) - 1.0; end
            S.tColl = inf;  if dist.on, S.tColl = dist.t0; end
            onoff = {'off', 'on'};
            set_param(MDL, 'StopTime', num2str(tr.t(end)));
            try, set_param(MDL, 'SimMechanicsOpenEditorOnUpdate', onoff{cb3D.Value + 1}); catch, end
            S.res = struct();
            for m = 1:numel(modes)
                cfg = struct('P', Pr, 'traj', tr, 'closed', strcmp(modes{m}, 'closed'), 'dist', dist);
                assignin('base', 'SCARA4_CFG', cfg);
                say(sprintf('Simulating %s loop, %.1f s of motion ...', upper(modes{m}), tr.t(end)));
                tic;  out = sim(MDL);
                S.res.(modes{m}) = parseLog(out);
                say(sprintf('  done in %.0f s', toc));
            end
            showResults();
        catch err
            report(err);
        end
        busy(false);
    end

%% ---------------- Model handling ----------------
    function ensureModel()
        if bdIsLoaded(MDL), return; end
        loc = fullfile(paths.resultsDir, 'SCARA4_ctrl_location.mat');
        if isfile(loc)
            s = load(loc);
            if isfield(s, 'modelDir'), mdir = s.modelDir; else, mdir = s.xmlDir; end
            slx = fullfile(mdir, [MDL '.slx']);
            if isfile(slx)
                addpath(mdir);  defaultCfg();  load_system(slx);  return
            end
        end
        buildModel();
    end

    function buildModel()
        defaultCfg();
        say('Building SCARA4_ctrl.slx from the XML (30-60 s) ...');
        try
            SCARA4_build_control_model();
        catch err
            if any(strcmp(err.identifier, {'SCARA4:noXml', 'SCARA4:manyXml'}))
                [f, p] = uigetfile('*.xml', 'Select the SolidWorks Simscape XML export');
                if isequal(f, 0), rethrow(err); end
                SCARA4_build_control_model(fullfile(p, f));
            else
                rethrow(err);
            end
        end
        say('Model built.');
    end

    function defaultCfg()
        cfg = struct('P', P, 'traj', scara4_make_traj(P, zeros(2,4), 1), 'closed', true, ...
            'dist', struct('on', false, 'axis', 1, 'mag', 0, 't0', 0, 'dur', 0));
        assignin('base', 'SCARA4_CFG', cfg);
    end

    function Lg = parseLog(out)
        ts = out.get('ctrl_log');
        D = squeeze(ts.Data);
        if size(D, 2) ~= P.NDIAG, D = D.'; end
        Lg.t = ts.Time(:);
        Lg.qr = D(:,1:4);  Lg.qhat = D(:,5:8);  Lg.q = D(:,9:12);  Lg.lead = D(:,13:16);
        Lg.f = D(:,17:20);  Lg.I = D(:,21:24);  Lg.slips = D(:,25:28);
    end

%% ---------------- Results ----------------
    function showResults()
        SCu = [1/d, P.S_SIGN(2)*1000, 1/d, 1/d];       % Z shown as mm UP
        md = fieldnames(S.res);
        for a = 1:4
            ax = axJ(a);  cla(ax);  hold(ax, 'on');
            for m = 1:numel(md)
                Lg = S.res.(md{m});
                plot(ax, Lg.t, (Lg.q(:,a) - Lg.qr(:,a))*SCu(a), 'Color', CLR.(md{m}), 'LineWidth', 1.1);
            end
            if isfinite(S.tColl), xline(ax, S.tColl, ':', 'collision'); end
            legend(ax, md, 'Location', 'best');  hold(ax, 'off');
        end
        cla(axXY);  hold(axXY, 'on');  cla(axTip);  hold(axTip, 'on');
        ref = fk(S.res.(md{1}).qr)*1000;
        plot(axXY, ref(:,1), ref(:,2), 'k--', 'LineWidth', 1.2);
        rows = {};
        for m = 1:numel(md)
            Lg = S.res.(md{m});  xy = fk(Lg.q)*1000;
            plot(axXY, xy(:,1), xy(:,2), 'Color', CLR.(md{m}), 'LineWidth', 1.1);
            tip = sqrt(sum((xy - fk(Lg.qr)*1000).^2, 2));
            plot(axTip, Lg.t, tip, 'Color', CLR.(md{m}), 'LineWidth', 1.1);
            mv = Lg.t < S.tColl;  if ~any(mv), mv(:) = true; end
            for a = 1:4
                e = (Lg.q(:,a) - Lg.qr(:,a))*SCu(a);
                rows(end+1, :) = {md{m}, TAG{a}, round(max(abs(e(mv))), 3), round(e(end), 3), ...
                    UNIT{a}, Lg.slips(end,a), round(max(abs(Lg.f(:,a)))/1e3, 1)}; %#ok<AGROW>
            end
            rows(end+1, :) = {md{m}, 'Tool XY', round(max(tip(mv)), 3), round(tip(end), 3), ...
                'mm', '', ''}; %#ok<AGROW>
        end
        legend(axXY, [{'reference'}; md], 'Location', 'best');  axis(axXY, 'equal');
        legend(axTip, md, 'Location', 'best');
        if isfinite(S.tColl), xline(axTip, S.tColl, ':', 'collision'); end
        hold(axXY, 'off');  hold(axTip, 'off');
        tbRes.Data = rows;
        say('Results updated. "Max error" excludes the collision period.');
    end

%% ---------------- Kinematics ----------------
    function qs = user2sim(u)
        qs = [u(:,1)*d, P.S_SIGN(2)*u(:,2)/1000, u(:,3)*d, u(:,4)*d];
    end

    function xy = fk(qs)
        g1 = P.Q0(1) + P.S_SIGN(1)*qs(:,1);
        g2 = P.Q0(3) + P.S_SIGN(3)*qs(:,3);
        xy = [P.BASE_XY(1) + P.L1*cos(g1) + P.L2*cos(g1 + g2), ...
              P.BASE_XY(2) + P.L1*sin(g1) + P.L2*sin(g1 + g2)];
    end

    function [ok, u, msg] = ik(Xmm, Ymm, opposite)
        dx = Xmm/1000 - P.BASE_XY(1);  dy = Ymm/1000 - P.BASE_XY(2);
        c2 = (dx^2 + dy^2 - P.L1^2 - P.L2^2)/(2*P.L1*P.L2);
        ok = abs(c2) <= 1;  u = [];  msg = '';
        if ~ok
            msg = sprintf('Point is %.1f mm from J1; reachable range is %.1f to %.1f mm.', ...
                hypot(dx, dy)*1000, abs(P.L1 - P.L2)*1000, (P.L1 + P.L2)*1000);
            return
        end
        sg = sign(P.Q0(3));  if opposite, sg = -sg; end
        g2 = sg*acos(c2);
        g1 = atan2(dy, dx) - atan2(P.L2*sin(g2), P.L1 + P.L2*cos(g2));
        wr = @(x) mod(x + pi, 2*pi) - pi;
        u = [wr(P.S_SIGN(1)*(g1 - P.Q0(1))), wr(P.S_SIGN(3)*(g2 - P.Q0(3)))]/d;
    end

%% ---------------- Helpers ----------------
    function h = lbl(row, txt, bold)
        h = uilabel(L, 'Text', txt);  h.Layout.Row = row;  h.Layout.Column = 1;
        if nargin > 2 && bold, h.FontWeight = 'bold';  h.Layout.Column = [1 2]; end
    end

    function place(h, row, col)
        h.Layout.Row = row;  h.Layout.Column = col;
    end

    function say(msg)
        taStat.Value = [taStat.Value(:); {msg}];
        try, scroll(taStat, 'bottom'); catch, end
        drawnow;
    end

    function busy(tf)
        st = {'on', 'off'};  e = st{tf + 1};
        btC.Enable = e;  btO.Enable = e;  btB.Enable = e;  btRb.Enable = e;
        drawnow;
    end

    function report(err)
        fprintf(2, '%s\n', getReport(err, 'extended'));
        say(['ERROR: ' err.message]);
        uialert(fig, err.message, 'Simulation error');
    end
end
