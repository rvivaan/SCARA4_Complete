function e = test_point_errors(model, DS, C)
%TEST_POINT_ERRORS  Position error of the test point (nozzle tip) per configuration.
m = size(DS.Q,1);  e = zeros(m,1);
for k = 1:m
    p = predict_pose(model, DS.Q(k,:).')*[C.Pt(:); 1];
    e(k) = norm(p(1:3).' - DS.Pt_true(k,:));
end
end
