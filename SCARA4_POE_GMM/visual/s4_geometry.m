function geo = s4_geometry(S)
%S4_GEOMETRY  3-D bodies of SCARA4 drawn in WORLD coordinates at the home pose.
%   Because POE twists live in the base frame, body i is placed at any pose by
%   the 4x4 matrix T_i = e^{xi1 q1}...e^{xii qi} (see s4_set_pose).
%   Bodies: 0 base (fixed), 1 column (J1), 2 carriage + arm 1 (Z), 3 arm 2 (J2), 4 tool (J3).
%   If STL files are given in S.V.stl (exported from SolidWorks in ASSEMBLY coordinates
%   at the exported pose), they are used instead of the simple shapes.
R = S.R; V = S.V; z2 = R.pJ2(3); zt = R.tipZ;
pZ = R.pJ1(1:2) + [-0.0326; 0.0346];       % lead-screw position (CAD guide)
nom = s4_nominal_model(R);
names = {'base','column','carriage','link2','tool'};
col = {[0.35 0.37 0.40], [0.70 0.72 0.75], [0.15 0.45 0.80], [0.95 0.55 0.10], [0.30 0.30 0.30]};
geo = struct('name', names, 'link', {0,1,2,3,4}, 'parts', {{}});
[Vt, Ft] = s4_prim_cyl(R.pJ1, 0.065, 0, 0.05); add(1, Vt, Ft, col{1});
[Vt, Ft] = s4_prim_cyl(R.pJ1, 0.022, 0.05, 0.43); add(2, Vt, Ft, col{2});
[Vt, Ft] = s4_prim_cyl(pZ, 0.004, 0.05, 0.43, 12); add(2, Vt, Ft, [0.85 0.75 0.30]);
[Vt, Ft] = s4_prim_cyl(R.pJ1, 0.040, 0.43, 0.445); add(2, Vt, Ft, col{1});
[Vt, Ft] = s4_prim_cyl(R.pJ1, 0.040, z2 - 0.03, z2 + 0.02); add(3, Vt, Ft, col{3});
[Vt, Ft] = s4_prim_bar(R.pJ1, R.pJ2, 0.060, z2 - 0.015, z2 + 0.015); add(3, Vt, Ft, col{3});
[Vt, Ft] = s4_prim_cyl(R.pJ2, 0.030, z2 - 0.02, z2 + 0.035); add(3, Vt, Ft, [0.20 0.20 0.22]);
[Vt, Ft] = s4_prim_bar(R.pJ2, R.pJ3, 0.050, z2 - 0.045, z2 - 0.020); add(4, Vt, Ft, col{4});
[Vt, Ft] = s4_prim_cyl(R.pJ3, 0.021, z2 - 0.020, z2 + 0.005); add(4, Vt, Ft, [0.20 0.20 0.22]);
[Vt, Ft] = s4_prim_cyl(R.pJ3, 0.012, zt + 0.02, z2 - 0.045); add(5, Vt, Ft, col{5});
[Vt, Ft] = s4_prim_cyl(nom.M(1:2,4), 0.004, zt, zt + 0.02, 12); add(5, Vt, Ft, [0.9 0.9 0.9]);
Pw = s4_points(nom.M, R.P0);
for k = 1:size(Pw, 2)
    [Vt, Ft] = s4_prim_sphere(Pw(:,k), 0.0045); add(5, Vt, Ft, [0.10 0.80 0.30]);
end
% optional STL meshes
for b = 1:5
    f = V.stl.(names{b});
    if ~isempty(f) && isfile(f)
        TR = stlread(f);
        geo(b).parts = {struct('V', TR.Points*V.stlScale, 'F', TR.ConnectivityList, 'c', col{b})};
    end
end
    function add(bIdx, Vv, Ff, clr)
        geo(bIdx).parts{end+1} = struct('V', Vv, 'F', Ff, 'c', clr);
    end
end
