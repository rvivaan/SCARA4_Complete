function DS = generate_dataset4(R, m, C, rs)
%GENERATE_DATASET4  m random poses -> encoder joint readings, noisy marker positions,
%   Arun pose, true nozzle-tip position.
Qtrue = C.q_min + rand(rs, m, 4).*(C.q_max - C.q_min);    % where the motors actually are
eq   = 2*pi/C.enc_cpr;
DS.Q = round(Qtrue.*C.N/eq)*eq./C.N;                       % what the 14-bit encoders report
s = size(C.P0,1);  DS.Pm = cell(1,m);  DS.Theta = cell(1,m);  DS.Pt_true = zeros(m,3);
for k = 1:m
    g = actual_pose4(R, Qtrue(k,:).', sign(rand(rs,3,1) - 0.5));
    P = (g(1:3,1:3)*C.P0.' + g(1:3,4)).';
    P = P + C.noise.gauss_mm*randn(rs,s,3) + C.noise.uniform_mm*(2*rand(rs,s,3) - 1);
    DS.Pm{k} = P;  DS.Theta{k} = arun_svd(C.P0, P);
    pt = g*[C.Pt(:); 1];  DS.Pt_true(k,:) = pt(1:3).';
end
end
