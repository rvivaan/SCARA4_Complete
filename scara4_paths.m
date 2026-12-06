function P = scara4_paths()
%SCARA4_PATHS  Central path resolver for the SCARA4_Complete repository.
%   Returns a struct with fields:
%     root            : repository root directory
%     cadXml          : full path to the newest valid Simscape Multibody XML under cad/
%     cadDir          : folder holding cadXml (or cad/simscape_export fallback)
%     stepDirs        : cell array of folders searched for STEP/STL geometry
%     resultsDir      : data/results/ (created if missing by callers)
%     firmwareInclude : firmware/include/
%
%   To override locally without modifying tracked files, create scara4_paths_local.m
%   (git-ignored) at the repo root with signature:  P = scara4_paths_local(P)

root = fileparts(mfilename('fullpath'));
if isempty(root), root = pwd; end

cadRoot = fullfile(root, 'cad');
cadXml = '';
if isfolder(cadRoot)
    cands = dir(fullfile(cadRoot, '**', '*.xml'));
    bestTime = -inf;
    for k = 1:numel(cands)
        if cands(k).isdir, continue; end
        fp = fullfile(cands(k).folder, cands(k).name);
        if is_simscape_xml(fp) && cands(k).datenum > bestTime
            bestTime = cands(k).datenum;
            cadXml = fp;
        end
    end
end

if ~isempty(cadXml)
    cadDir = fileparts(cadXml);
else
    cadDir = fullfile(cadRoot, 'simscape_export');
end

P = struct();
P.root = root;
P.cadXml = cadXml;
P.cadDir = cadDir;
P.stepDirs = {cadDir, fullfile(cadRoot, 'solidworks'), fullfile(cadRoot, 'stl'), cadRoot};
P.resultsDir = fullfile(root, 'data', 'results');
P.firmwareInclude = fullfile(root, 'firmware', 'include');
P.calibFixturesDir = fullfile(root, 'cad', 'calibration_fixtures');
P.calibPointsCsv = fullfile(P.calibFixturesDir, 'points.csv');
P.calibTipParamsCsv = fullfile(P.calibFixturesDir, 'tip_params.csv');

if exist('scara4_paths_local', 'file') == 2
    P = scara4_paths_local(P);
end
end

function tf = is_simscape_xml(fp)
tf = false;
fid = fopen(fp, 'r');
if fid < 0, return; end
c = onCleanup(@() fclose(fid));
txt = fread(fid, 4096, '*char')';
tf = contains(txt, 'SimscapeMultibodyImportXML') || contains(txt, 'InstanceTree');
end
