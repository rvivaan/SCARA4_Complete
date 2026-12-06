function s4_setup_axes3d(ax)
%S4_SETUP_AXES3D  Common look of the 3-D view.
axis(ax, 'equal'); grid(ax, 'on'); box(ax, 'on');
xlim(ax, [-0.15 0.42]); ylim(ax, [-0.18 0.42]); zlim(ax, [-0.012 0.47]);
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
view(ax, 140, 24); camlight(ax, 'headlight'); lighting(ax, 'gouraud');
set(ax, 'Color', [0.98 0.98 1]);
end
