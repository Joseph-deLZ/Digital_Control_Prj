% import_and_plot_prbs_csv.m
% imports the newest prbs_response_*.csv next to this script and plots the PRBS open loop test on
% stacked plots that share the time axis: temperatures, T - Ta and duty cycle. It can run while the
% logger is still writing the file, from a second MATLAB instance, since the logger holds the first.

here     = fileparts(mfilename('fullpath'));
files    = dir(fullfile(here, 'prbs_response_*.csv'));
assert(~isempty(files), 'no prbs_response_*.csv in %s', here);
names    = sort({files.name});  % the names carry the start time, so the last one is the newest
%csv_path = fullfile(here, names{end});
csv_path = 'C:\Users\jhdel\Digital_Control_Prj\src\open_loop_test-prbs\prbs_response_2026-10-12T17-52-33.csv';


opts = detectImportOptions(csv_path, 'CommentStyle', '#');
opts = setvartype(opts, {'prbs_state'}, 'string');
prbs_table = readtable(csv_path, opts);

t_h        = prbs_table.t_s / 3600;
prbs_start = find(prbs_table.prbs_state ~= "--", 1);  % first sample whose duty the PRBS set

figure
tl = tiledlayout(3, 1, 'TileSpacing', 'compact');
title(tl, sprintf('Resposta à PRBS em malha aberta - %s', names{end}), 'Interpreter', 'none');

ax(1) = nexttile;
plot(t_h, [prbs_table.T_C prbs_table.Ta_C], 'LineWidth', 1);
ylabel('temperatura [°C]');
legend('T (carga)', 'T_{amb}', 'Location', 'best', 'AutoUpdate', 'off');

ax(2) = nexttile;
plot(t_h, prbs_table.dT_C, 'LineWidth', 1);
ylabel('T - T_{amb} [°C]');

ax(3) = nexttile;
stairs(t_h, prbs_table.duty_counts, 'LineWidth', 1);
ylabel('duty cycle (16b)');
xlabel('tempo [h]');

linkaxes(ax, 'x');
xlim(ax(1), [t_h(1) t_h(end)]);
for a = ax
    grid(a, 'on');
    if ~isempty(prbs_start)
        xline(a, t_h(prbs_start), '--');
    end
end
if ~isempty(prbs_start)
    text(ax(1), t_h(prbs_start), ax(1).YLim(2), ' início da PRBS', 'VerticalAlignment', 'top');
end
