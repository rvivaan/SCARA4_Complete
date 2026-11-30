function g = predict_pose(model, q)
%PREDICT_POSE  Calibrated FK: 'base' g* = e^{xi_g(q)} g (paper Eq. 17); 'tool' g* = g e^{xi_g(q)}.
g = poe_fk(model.Xi, model.xst, q(:));
if ~isempty(model.G)
    Eg = exp_twist(gmr_predict(model.G, q), 1);
    if strcmpi(model.frame,'base'), g = Eg*g; else, g = g*Eg; end
end
end
