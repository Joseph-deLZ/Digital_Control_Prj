% plot_prbs_response_cropped.m
% the first figure of system_identification.m, the open loop PRBS test of the CSV the identification uses, with
% only its temperatures and PRBS plots and without most of the end of the test. The preheat stays in; of the
% hours the duty then stays constant, until the test stops, only the first minutes do. Saves the figure in
% prbs-figures/, as a vector PDF for LaTeX and as an editable .fig.

MINUTES_AFTER_LAST_STEP = 30;  % of the constant end, the part kept after the last PRBS step

here     = fileparts(mfilename('fullpath'));
csv_path = fullfile(here, 'csv', 'prbs_response_2026-10-12T17-52-33.csv');
[~, csv_name, csv_ext] = fileparts(csv_path);

opts = detectImportOptions(csv_path, 'CommentStyle', '#', 'Delimiter', ',');
opts = setvartype(opts, {'prbs_state'}, 'string');
prbs_table = readtable(csv_path, opts);

prbs_start = find(prbs_table.prbs_state ~= "--", 1);                  % first sample whose duty the PRBS set
last_step  = find(diff(prbs_table.duty_counts) ~= 0, 1, 'last') + 1;  % from here on the duty no longer changes
last_shown = find(prbs_table.t_s <= prbs_table.t_s(last_step) + 60 * MINUTES_AFTER_LAST_STEP, 1, 'last');
shown      = prbs_table(1:last_shown, :);
t_h        = shown.t_s / 3600;

% undocked, so that the size holds: the other PDFs in prbs-figures are whole figures of this size, 1155 x 597 pt
% (1540 x 796 px at 96 px/in). Saved whole as well, this one comes out at the same scale as them in the report
fig = figure('WindowStyle', 'normal', 'Position', [1 1 1540 796]);
theme(fig, "light")
tl = tiledlayout(2, 1, 'TileSpacing', 'compact');
title(tl, sprintf('Resposta ao PRBS em malha aberta - %s%s', csv_name, csv_ext), 'Interpreter', 'none');

ax(1) = nexttile;
plot(t_h, [shown.T_C shown.Ta_C], 'LineWidth', 1);
ylabel('temperatura [°C]');
% halfway up, between Ta and T, the plot is empty from the PRBS start on: the legend goes on the right end and
% the label of the PRBS start on the left end, next to its line
legend('T (carga)', 'T_{amb}', 'Location', 'east', 'AutoUpdate', 'off');

ax(2) = nexttile;
stairs(t_h, shown.duty_counts, 'LineWidth', 1);
[prbs_min, prbs_max] = bounds(shown.duty_counts);
prbs_margin = 0.1 * (prbs_max - prbs_min);
ylim([prbs_min - prbs_margin, prbs_max + prbs_margin]);  % the automatic limits leave the high level against the top of the box
ylabel('prbs_{16b}');
xlabel('tempo [h]');

linkaxes(ax, 'x');
xlim(ax(1), [t_h(1) t_h(end)]);
for a = ax
    grid(a, 'on');
end
xline(ax(1), t_h(prbs_start), '--', 'início do PRBS', 'LabelOrientation', 'horizontal', ...
      'LabelVerticalAlignment', 'middle');
xline(ax(2), t_h(prbs_start), '--');

fig_dir  = fullfile(here, 'prbs-figures');
fig_name = replace(csv_name, 'prbs_response_', 'prbs_response-cropped_');
exportgraphics(fig, fullfile(fig_dir, [fig_name '.pdf']), 'ContentType', 'vector', 'Padding', 'figure');  % for LaTeX
savefig(fig, fullfile(fig_dir, [fig_name '.fig']));  % editable, to reopen in MATLAB
