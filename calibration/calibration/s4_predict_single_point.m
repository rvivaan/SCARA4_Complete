function p = s4_predict_single_point(mdl, q, P0)
%S4_PREDICT_SINGLE_POINT  Predict 3D tip position [m] for a single-point model.
%   p = s4_points(s4_fk(mdl.XI, mdl.M, q), P0) + GMR translation correction (if present).
if nargin < 3 || isempty(P0), P0 = [0; 0; 0]; end
p = s4_points(s4_fk(mdl.XI, mdl.M, q), P0);
if isfield(mdl, 'gmm') && ~isempty(mdl.gmm)
    gm = mdl.gmm;
    qs = (q(:)' - gm.muX(4:7)) ./ gm.sdX(4:7);
    ys = s4_gmr(gm.G, qs, 4:7, 1:3);
    de = (ys .* gm.sdX(1:3) + gm.muX(1:3))';
    p = p + de;
end
end
