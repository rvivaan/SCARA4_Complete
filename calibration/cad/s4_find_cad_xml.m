function xmlPath = s4_find_cad_xml()
%S4_FIND_CAD_XML  Locate the SolidWorks Simscape Multibody XML export.
%   Searches scara4_paths().cadDir first when scara4_paths is available, then
%   falls back to standard repo locations (cad/simscape_export, cad/, CAD_sim/).

xmlPath = '';
searchDirs = {};
if exist('scara4_paths', 'file') == 2
    paths = scara4_paths();
    if isfield(paths, 'cadXml') && ~isempty(paths.cadXml) && isfile(paths.cadXml)
        xmlPath = paths.cadXml;
        return
    end
    if isfield(paths, 'cadDir') && isfolder(paths.cadDir)
        searchDirs{end+1} = paths.cadDir;
    end
end

here = fileparts(mfilename('fullpath'));
calRoot = fileparts(here);
repoRoot = fileparts(calRoot);
searchDirs = [searchDirs, {
    fullfile(repoRoot, 'cad', 'simscape_export')
    fullfile(repoRoot, 'cad')
    fullfile(repoRoot, 'CAD_sim')
    calRoot
}];

bestTime = -inf;
for d = 1:numel(searchDirs)
    if ~isfolder(searchDirs{d}), continue; end
    cands = dir(fullfile(searchDirs{d}, '**', '*.xml'));
    for k = 1:numel(cands)
        if cands(k).isdir, continue; end
        fp = fullfile(cands(k).folder, cands(k).name);
        fid = fopen(fp, 'r');
        if fid < 0, continue; end
        txt = fread(fid, 4096, '*char')';
        fclose(fid);
        if (contains(txt, 'SimscapeMultibodyImportXML') || contains(txt, 'InstanceTree')) && cands(k).datenum > bestTime
            bestTime = cands(k).datenum;
            xmlPath = fp;
        end
    end
    if ~isempty(xmlPath), return; end
end
end
