function Q = s4_sample_poses(R, m)
%S4_SAMPLE_POSES  m random joint configurations inside the joint limits (m x 4).
lo = R.qlim(:,1)'; hi = R.qlim(:,2)';
Q = lo + rand(m, 4).*(hi - lo);
end
