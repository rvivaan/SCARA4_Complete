function fig = s4_plot_results(res)
%S4_PLOT_RESULTS  Paper-style result figure: Fig. 2 (a, b) and Table I for SCARA4.
names = res.names; col = res.colors; tab = res.table;
fig = figure('Name', 'SCARA4 calibration results (paper Fig. 2 / Table I layout)', 'Color', 'w', ...
    'Position', [60 60 1400 820]);
ax1 = subplot(2, 2, 1, 'Parent', fig); hold(ax1, 'on'); grid(ax1, 'on');
ax2 = subplot(2, 2, 2, 'Parent', fig); hold(ax2, 'on'); grid(ax2, 'on');
for k = 1:numel(names)
    plot(ax1, res.errTrain(:,k), '-', 'Color', col{k}, 'LineWidth', 1.1, 'DisplayName', names{k});
    plot(ax2, res.errTest{end}(:,k), '-', 'Color', col{k}, 'LineWidth', 1.1, 'DisplayName', names{k});
end
title(ax1, sprintf('(a) training set (%d poses)', size(res.errTrain, 1)));
title(ax2, sprintf('(b) test set (%d poses)', size(res.errTest{end}, 1)));
for ax = [ax1 ax2]
    xlabel(ax, 'measurement configuration order'); ylabel(ax, 'position error [mm]');
    legend(ax, 'Location', 'northeast');
end
ax3 = subplot(2, 2, 3, 'Parent', fig);
b = bar(ax3, tab, 'grouped');
for k = 1:numel(b), b(k).FaceColor = col{k}; end
grid(ax3, 'on'); legend(ax3, names, 'Location', 'northeast');
set(ax3, 'XTickLabel', [{'train'}, arrayfun(@(t) sprintf('test %d', t), 1:size(tab,1)-1, 'UniformOutput', false)]);
ylabel(ax3, 'mean error [mm]'); title(ax3, '(c) mean test-point error per data set');
rowNames = [{'1 (train)'}, arrayfun(@(t) sprintf('%d (test)', t+1), 1:size(tab,1)-1, 'UniformOutput', false)];
uitable(fig, 'Data', round(tab', 3), 'ColumnName', rowNames, 'RowName', names, ...
    'Units', 'normalized', 'Position', [0.56 0.12 0.40 0.25], 'FontSize', 11);
annotation(fig, 'textbox', [0.56 0.38 0.40 0.05], 'String', ...
    'Table I layout: mean errors [mm] per data set', 'EdgeColor', 'none', 'FontWeight', 'bold');
red = 100*(1 - mean(tab(2:end,5))/mean(tab(2:end,3)));
annotation(fig, 'textbox', [0.56 0.03 0.40 0.06], 'String', sprintf(['POE-P-GMM vs POE-P: %.0f%% lower error ' ...
    'on the test sets; vs nominal: %.0f%% lower.'], red, 100*(1 - mean(tab(2:end,5))/mean(tab(2:end,1)))), ...
    'EdgeColor', 'none');
end
