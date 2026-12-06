function hs = s4_draw_scene(ax, S, showRack)
%S4_DRAW_SCENE  Table, 3x3 vial rack and a measurement-system ("tracker") marker.
if nargin < 3, showRack = true; end
J = S.J; hold(ax, 'on');
[V, F] = s4_prim_extrude([-0.15 -0.18; 0.40 -0.18; 0.40 0.42; -0.15 0.42], -0.012, 0);
patch('Parent', ax, 'Vertices', V, 'Faces', F, 'FaceColor', [0.93 0.92 0.88], 'EdgeColor', 'none');
hs.vials = gobjects(0); hs.centers = s4_vial_centers(J);
if showRack
    c = J.rackCenter; w = 1.6*J.pitch + 2*J.vialR;
    [V, F] = s4_prim_extrude([c(1)-w c(2)-w; c(1)+w c(2)-w; c(1)+w c(2)+w; c(1)-w c(2)+w], 0, 0.012);
    patch('Parent', ax, 'Vertices', V, 'Faces', F, 'FaceColor', [0.55 0.42 0.30], 'EdgeColor', 'none', 'FaceLighting', 'gouraud');
    for k = 1:9
        [V, F] = s4_prim_cyl(hs.centers(:,k), J.vialR, 0.012, J.vialTopZ, 20);
        hs.vials(k) = patch('Parent', ax, 'Vertices', V, 'Faces', F, 'FaceColor', [0.75 0.88 0.98], ...
            'FaceAlpha', 0.55, 'EdgeColor', 'none', 'FaceLighting', 'gouraud');
        text(ax, hs.centers(1,k), hs.centers(2,k), J.vialTopZ + 0.012, num2str(k), ...
            'HorizontalAlignment', 'center', 'FontSize', 8, 'Color', [0.2 0.2 0.5]);
    end
end
hs.tracker = [0.42; -0.12; 0.30];
[V, F] = s4_prim_extrude(hs.tracker(1:2)' + [-0.02 -0.05; 0.02 -0.05; 0.02 0.05; -0.02 0.05], ...
    hs.tracker(3) - 0.03, hs.tracker(3) + 0.03);
patch('Parent', ax, 'Vertices', V, 'Faces', F, 'FaceColor', [0.15 0.15 0.15], 'EdgeColor', 'none');
text(ax, hs.tracker(1), hs.tracker(2), hs.tracker(3) + 0.05, 'measurement system', ...
    'HorizontalAlignment', 'center', 'FontSize', 8);
end
