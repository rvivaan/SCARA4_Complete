function animate_scara4(R, P, speed)
%ANIMATE_SCARA4  Top-view animation of a run.  speed = playback factor (default 4).
if nargin < 3, speed = 4; end
f = figure('Name','SCARA animation','Color','w');
ax1 = subplot(1,2,1,'Parent',f); hold(ax1,'on'); axis(ax1,'equal'); grid(ax1,'on');
plot(ax1, 1e3*P.vial_x, 1e3*P.vial_y, 'ro');
arm = plot(ax1, nan, nan, 'k-o', 'LineWidth', 3, 'MarkerFaceColor', 'y');
trail = plot(ax1, nan, nan, 'b-');
xlim(ax1, [-50 450]); ylim(ax1, [-250 250]); xlabel(ax1,'x [mm]'); ylabel(ax1,'y [mm]'); ttl = title(ax1,'');
ax2 = subplot(1,2,2,'Parent',f); grid(ax2,'on'); hold(ax2,'on');
zl = plot(ax2, [0 1], [0 0], 'm-', 'LineWidth', 6);
xlim(ax2,[-0.5 1.5]); ylim(ax2,[-30 10]); ylabel(ax2,'z platform [mm]'); title(ax2,'Z axis');
step = max(1, round(speed*0.04/P.Ts));
names = {'INIT','MOVE','LOWER','DISPENSE','RAISE','HOME','DONE'};
for n = 1:step:numel(R.t)
    if ~isvalid(f), return; end
    pts = squeeze(R.pts(n,:,:));
    set(arm, 'XData', 1e3*pts(1,:), 'YData', 1e3*pts(2,:));
    set(trail, 'XData', 1e3*R.xyz(1:n,1), 'YData', 1e3*R.xyz(1:n,2));
    set(zl, 'YData', 1e3*R.xyz(n,3)*[1 1]);
    set(ttl, 'String', sprintf('t = %.1f s   %s   vial %d', R.t(n), names{R.state(n)+1}, R.vial(n)));
    drawnow limitrate;  pause(0.04);
end
end
