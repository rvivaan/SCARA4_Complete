function g = s4_model_fk(mdl, q)
%S4_MODEL_FK  Tool pose of a model. With a trained GMM this is the augmented
%   model of paper Eq. (17):  g* = e^{xi_g(q)} e^{xi1 q1} ... e^{xin qn} M.
g = s4_fk(mdl.XI, mdl.M, q);
if isfield(mdl, 'gmm') && ~isempty(mdl.gmm)
    g = s4_exp(s4_gmm_predict(mdl.gmm, q))*g;
end
end
