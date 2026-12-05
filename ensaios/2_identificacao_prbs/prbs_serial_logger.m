function prbs_serial_logger
% prbs_serial_logger.m
% open loop test of main_prbs.cpp: writes each line the ESP32 sends over the serial port during the
% PRBS test to a new CSV file in csv/, next to this one, as soon as it arrives, echoes it to the
% command window and plots T_C, T_a, their difference and the duty the PRBS sets in real time, the
% same three plots system_identification.m draws from the CSV afterwards. Ctrl+C, or closing the
% figure, stops it and saves the figure in figures/, next to csv/.
%
% - the CSV and the figure are named after the start time, prbs_response_<yyyy-MM-ddTHH-mm-ss>, with
%   the extensions .csv and .fig: the date and the 'T' of ISO 8601, with '-' in place of the ':'
%   Windows doesn't allow in file names
% - starting the logger reboots the board, so the capture begins at the firmware's CSV header,
%   and the test (preheat, then PRBS) starts over along with it
% - only one program at a time can hold the port: close the PlatformIO monitor before starting
%   the logger, and stop the logger before an upload
%
% a function rather than a script: onCleanup only runs when a function exits, and that is what
% lets Ctrl+C still close the file and save the figure

PORT       = 'COM3';
BAUD_RATE  = 115200;
OP_POINT_C = 60;   % the operating point of the process, the one the identification is around
CSV_HEADER = 't_s,prbs_state,duty_counts,duty_pct,T_C,Ta_C,dT_C';   % the firmware's columns

started = datetime('now');
% the port is opened before anything is written, so one that can't be opened (held by the
% PlatformIO monitor, say) leaves no empty CSV or figure behind
port    = serialport(PORT, BAUD_RATE);  % lines sent by the firmware end in LF by default

name     = ['prbs_response_' char(started, 'yyyy-MM-dd''T''HH-mm-ss')];
here     = fileparts(mfilename('fullpath'));
csv_dir  = fullfile(here, 'csv');
fig_dir  = fullfile(here, 'figures');
if ~isfolder(csv_dir), mkdir(csv_dir); end
if ~isfolder(fig_dir), mkdir(fig_dir); end
csv_file = fullfile(csv_dir, [name '.csv']);
fig_file = fullfile(fig_dir, [name '.fig']);

% 'a' flushes after every write ('A' would not), so the file on disk keeps up with the port; and
% two starts within the same second append to one file instead of overwriting it
[file, msg] = fopen(csv_file, 'a');
if file < 0
    error('prbs_serial_logger:fopen', 'cannot open %s: %s', csv_file, msg);
end
close_file = onCleanup(@() fclose(file));

% the figure is saved when the logger stops: on Ctrl+C, or an error, by onCleanup; on closing it,
% by its CloseRequestFcn, before it goes
plt = make_plot([name '.csv'], OP_POINT_C, CSV_HEADER);
plt.fig.CloseRequestFcn = @(fig, ~) close_figure(fig, fig_file);
save_fig = onCleanup(@() save_figure(plt.fig, fig_file));

% on the board, RTS drives EN and DTR drives GPIO0. A pulse on RTS alone reboots the chip into the
% firmware, as esptool does after an upload, and leaves both lines deasserted, the idle state that
% keeps it running
setDTR(port, false);   % GPIO0 high: boot the firmware, not the download mode
setRTS(port, true);    % EN low: chip held in reset
pause(0.1);
flush(port, 'input');  % the bytes that arrived before the reset
setRTS(port, false);   % EN high: chip boots

fprintf(file, '# logger: %s, %s at %d baud\n', char(started, 'yyyy-MM-dd HH:mm:ss'), PORT, BAUD_RATE);
fprintf('logging %s into %s; Ctrl+C or closing the figure stops\n', PORT, csv_file);

while isvalid(plt.fig)
    % '' also when Timeout (10 s) runs out before a whole line, since readline then returns []
    rx_line = char(readline(port));
    rx_line = regexprep(rx_line, '[^\x20-\x7E]', '');  % CR, and any noise a reset leaves on the line
    if isempty(rx_line)
        continue
    end

    % lines that start with '#' and CSV rows, made of letters, digits and _ . , - alone, go in as
    % they are. Anything else, like the firmware's late reads warning, the boot ROM's lines after a
    % reset or a panic dump, goes in as a comment, so the file still parses and the event stays on
    % record
    if rx_line(1) ~= '#' && isempty(regexp(rx_line, '^[\w.,-]+$', 'once'))
        rx_line = sprintf('# %s', rx_line);
    end

    fprintf(file, '%s\n', rx_line);
    fprintf('%s\n', rx_line);
    plt = plot_row(plt, rx_line);
end
end


function plt = make_plot(csv_name, op_point_c, csv_header)
% the three plots of the test: the temperatures, their difference and the duty, in steps, against
% the time in hours. The curves get the firmware's rows as they arrive
plt.fig = figure('Name', 'Malha aberta - resposta ao PRBS', 'NumberTitle', 'off');
theme(plt.fig, "light")
tiles = tiledlayout(plt.fig, 3, 1, 'TileSpacing', 'compact');
title(tiles, sprintf('Resposta ao PRBS em malha aberta - %s', csv_name), 'Interpreter', 'none');

plt.ax(1) = nexttile(tiles);
temps     = plot(plt.ax(1), NaN, NaN, NaN, NaN, 'LineWidth', 1);
plt.y     = temps(1);
plt.ta    = temps(2);
ylabel(plt.ax(1), 'temperatura [°C]');
% off: the dashed lines added from here on, the operating point and the two instants of the PRBS,
% stay out of the legend
legend(plt.ax(1), 'T_C', 'T_a', 'Location', 'best', 'AutoUpdate', 'off');
op_line       = yline(plt.ax(1), op_point_c, '--');
op_line.Color = plt.y.Color;   % the operating point, in the color of the curve of the load

plt.ax(2) = nexttile(tiles);
plt.dt    = plot(plt.ax(2), NaN, NaN, 'LineWidth', 1);
ylabel(plt.ax(2), 'T_C - T_a [°C]');

plt.ax(3) = nexttile(tiles);
plt.duty  = stairs(plt.ax(3), NaN, NaN, 'LineWidth', 1);
ylabel(plt.ax(3), 'PRBS_{16b}');
xlabel(plt.ax(3), 'tempo [h]');

for a = plt.ax
    grid(a, 'on');
end
% the curves start empty: plot makes none without a point. The three axes get the same t, so their
% x limits follow the data together, and tight they end at the last sample, as the figure of
% system_identification.m does (linkaxes would freeze them at the [0 1] they have before the first
% point)
set([temps; plt.dt; plt.duty], 'XData', [], 'YData', [])
set(plt.ax, 'XLimitMethod', 'tight')

plt.csv_header   = csv_header;
plt.n_cols       = numel(strsplit(csv_header, ','));
plt.prbs_started = false;   % the instants the vertical lines mark: where the PRBS takes the duty
plt.prbs_ended   = false;   % over, and where it leaves it
plt.levels       = {};      % the PRBS states whose duty is already written on the third plot

% a zoom moves the box the labels are placed against, and the listeners put them back on it. The
% limits changing with the curves raises no such event, so plot_row sees to that one
addlistener(plt.ax(1), 'YLim', 'PostSet', @(~, ~) stick_labels(plt));
addlistener(plt.ax(3), 'XLim', 'PostSet', @(~, ~) stick_labels(plt));
end


function plt = plot_row(plt, rx_line)
% adds one CSV row of the firmware to the curves, with the lines that mark the PRBS. Comments, the
% header and rows of another length are skipped
if rx_line(1) == '#' || ~isvalid(plt.fig)
    return   % a comment, or the figure was closed: the line still went in the CSV
end
if startsWith(rx_line, 't_s,')
    if ~strcmp(rx_line, plt.csv_header)
        warning('prbs_serial_logger:csv_header', ...
                'the firmware sends the columns %s, not %s: its rows are not plotted', rx_line, plt.csv_header);
    end
    return
end
% prbs_state is a word, so the row is split by its commas instead of read with one numeric format
fields = strsplit(rx_line, ',');
if numel(fields) ~= plt.n_cols
    return   % a row cut short by a reset, or one of another firmware
end
v = str2double(fields([1 3 5 6 7]));   % t_s, duty_counts, T_C, Ta_C and dT_C
if any(isnan(v))
    return   % a column the noise on the line left unreadable
end
state = fields{2};
t     = v(1) / 3600;   % in hours

% '--' is what the firmware sends whenever the PRBS does not set the duty: the preheat before it,
% and the hold of its last level afterwards
if ~strcmp(state, '--')
    if ~plt.prbs_started
        plt.prbs_started = true;
        mark_instant(plt, t, 'início do PRBS', 'left');
    end
    if ~ismember(state, plt.levels)
        plt.levels{end + 1} = state;
        % the level this state stands for, written once: the duty is on one of the two all along
        % the PRBS, so the high one goes over its line and the low one under its own, where no step
        % of the stairs reaches
        side = 'top';                      % the text under the line
        if strcmp(state, 'PRBS_HIGH')
            side = 'bottom';               % and over it
        end
        yline(plt.ax(3), v(2), ':');
        label_from_left(plt.ax(3), v(2), sprintf('%d', v(2)), side);
    end
elseif plt.prbs_started && ~plt.prbs_ended
    plt.prbs_ended = true;
    mark_instant(plt, t, 'fim do PRBS', 'right');
end

set(plt.y,    'XData', [plt.y.XData t],    'YData', [plt.y.YData v(3)])
set(plt.ta,   'XData', [plt.ta.XData t],   'YData', [plt.ta.YData v(4)])
set(plt.dt,   'XData', [plt.dt.XData t],   'YData', [plt.dt.YData v(5)])
set(plt.duty, 'XData', [plt.duty.XData t], 'YData', [plt.duty.YData v(2)])
stick_labels(plt)   % the box the labels are placed against moves with the curves
drawnow limitrate
end


function mark_instant(plt, t, str, side)
% one instant of the PRBS: a dashed vertical line across the three plots, named on the first one,
% on the side of the line where the plot has room
for a = plt.ax
    xline(a, t, '--');
end
label_above_box(plt.ax(1), t, str, side);
end


function label_above_box(ax, x, str, side)
% the name of a vertical line, written from the top of the box up, where it covers no curve. `side`
% is the end of the text that meets the line, 'left' leaving it to the right of the line and
% 'right' to the left, a space away from it either way; stick_labels keeps it on the border
if strcmp(side, 'left')
    str = [' ' str];
else
    str = [str ' '];
end
text(ax, x, ax.YLim(2), str, 'HorizontalAlignment', side, 'VerticalAlignment', 'bottom', ...
     'Clipping', 'off');
end


function label_from_left(ax, y, str, side)
% the value of a horizontal line, written just inside the left end of the box, over or under the
% line; stick_labels keeps it at the margin
text(ax, left_margin(ax), y, str, 'VerticalAlignment', side, 'Clipping', 'off');
end


function x = left_margin(ax)
% where a label written from the left end of the box starts: far enough in for the ticks, and for
% the vertical line of the start of the PRBS, ten minutes into a test of hours, to stay out of it
x = ax.XLim(1) + 0.04 * diff(ax.XLim);
end


function stick_labels(plt)
% the labels are written against the box, and the box moves: with the curves while the test runs,
% and on a zoom afterwards. Puts the names of the instants of the PRBS back on the top of the first
% one and the levels of the PRBS back at the left end of the third
for label = findobj(plt.ax(1), 'Type', 'text')'
    label.Position(2) = plt.ax(1).YLim(2);
end
for label = findobj(plt.ax(3), 'Type', 'text')'
    label.Position(1) = left_margin(plt.ax(3));
end
end


function save_figure(fig, fig_file)
% saves the figure, if it is still open. Its CloseRequestFcn goes back to the default first: the
% .fig keeps it, and one to a function of this file would leave the figure, when opened again,
% unable to close. It also makes closing the figure afterwards just close it
if ~isvalid(fig)
    return
end
fig.CloseRequestFcn = 'closereq';
savefig(fig, fig_file);
fprintf('figure saved to %s\n', fig_file);
end


function close_figure(fig, fig_file)
% CloseRequestFcn of the figure: saves it before it goes
save_figure(fig, fig_file);
delete(fig);
end
