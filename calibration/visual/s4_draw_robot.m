function h = s4_draw_robot(ax, geo, opt)
%S4_DRAW_ROBOT  Draw the robot bodies. Moving bodies sit in hgtransform objects so
%   a new pose only changes four 4x4 matrices (fast animation).
%   opt.alpha (1), opt.color ([] = own colours), opt.edge ('none')
if nargin < 3, opt = struct(); end
if ~isfield(opt, 'alpha'), opt.alpha = 1; end
if ~isfield(opt, 'color'), opt.color = []; end
h.tf = gobjects(1, 4); h.p = gobjects(0);
for i = 1:4, h.tf(i) = hgtransform('Parent', ax); end
for b = 1:numel(geo)
    if geo(b).link == 0, par = ax; else, par = h.tf(geo(b).link); end
    for k = 1:numel(geo(b).parts)
        pt = geo(b).parts{k}; c = pt.c;
        if ~isempty(opt.color), c = opt.color; end
        h.p(end+1) = patch('Parent', par, 'Vertices', pt.V, 'Faces', pt.F, 'FaceColor', c, ...
            'EdgeColor', 'none', 'FaceAlpha', opt.alpha, 'FaceLighting', 'gouraud', ...
            'AmbientStrength', 0.45, 'DiffuseStrength', 0.7, 'SpecularStrength', 0.2);
    end
end
end
