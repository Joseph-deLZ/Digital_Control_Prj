function pwm_manual_serial_logger
% pwm_manual_serial_logger.m
% open loop test of main_pwm_manual.cpp: the heater starts at the duty set by hand in the firmware
% (HEATER_DUTY_COUNTS), and a duty typed in the box below the plot is sent to it. Writes each line
% the ESP32 sends over the serial port to a new CSV file in csv/, next to this one, as soon as it
% arrives, echoes it to the command window and plots T_C, Ta, T_C - Ta and the duty the firmware holds
% the heater at in real time, each temperature with a dashed line at the mean of its last samples.
% Ctrl+C, or closing the figure, stops it and saves the figure in figures/, next to csv/.
%
% - the duty goes to the firmware with the Enviar button, in counts of the 16 bit PWM: a whole number
%   from 0 to 65535. The firmware applies it at the end of the sample period it arrives in and
%   confirms it with a comment line, shown beside the button. The duty plotted is the one of the CSV
%   lines, the firmware's: it steps where they change it, and each new one is named there
% - the dashed lines are moving averages, to tell when T has settled at a duty: the means of the
%   last N_T samples of T_C and of T_C - Ta, and of the last N_TA of Ta, or of all of them while there
%   are fewer. Each has its mean written on it, and how many samples that is in the legend, above
%   the axes. The CSV gets them too, in three columns after the firmware's: T_C_movavg, Ta_C_movavg
%   and dT_C_movavg, the same as movmean(x, [N-1 0]) over the firmware's columns
% - the CSV and the figure are named after the start time, manual_op_pwm_test_<yyyy-MM-ddTHH-mm-ss>,
%   with the extensions .csv and .fig: the date and the 'T' of ISO 8601, with '-' in place of the ':'
%   Windows doesn't allow in file names
% - starting the logger reboots the board, so the capture begins at the firmware's banner and CSV
%   header, with t from 0 and the heater back at HEATER_DUTY_COUNTS
% - only one program at a time can hold the port: close the PlatformIO monitor before starting
%   the logger, and stop the logger before an upload
%
% a function rather than a script: onCleanup only runs when a function exits, and that is what
% lets Ctrl+C still close the file and save the figure

PORT       = 'COM3';
BAUD_RATE  = 115200;
DUTY_FULL  = 2^16;            % 16 bit PWM: duty_counts is in counts, and counts / DUTY_FULL = duty cycle
DUTY_MAX   = DUTY_FULL - 1;   % the largest duty the firmware takes, in counts
CSV_HEADER = 't_s,duty_counts,T_C,Ta_C';             % the firmware's columns
AVG_HEADER = 'T_C_movavg,Ta_C_movavg,dT_C_movavg';   % the logger's, after them: the moving averages
% windows of the moving averages, in samples of 1 s, from the bench runs of 11/10 and 28/10:
% - T answers a duty step with a fast part, 63 % of it in 50-60 s, and a slow tail, 95 % in
%   230-540 s. 60 samples lag it by 30 s, so the line keeps up with the tail; and a longer window
%   would not hold any stiller, since at a fixed duty T wanders by ~0.1 °C past 10-30 s (Allan
%   deviation, 28/10)
% - the Allan deviation of Ta is lowest, ~0.03 °C, at 60-100 s (28/10), and grows past that as the
%   room drifts: 120 samples average its noise about as well as it gets, and a longer window would
%   only lag the room more
N_T  = 60;    % T_C and T_C - Ta
N_TA = 120;   % Ta

plt = make_plot(CSV_HEADER, AVG_HEADER, N_T, N_TA);

started = datetime('now');
% the port is opened before anything is written, so one that can't be opened (held by the
% PlatformIO monitor, say) leaves no empty CSV or figure behind
port    = serialport(PORT, BAUD_RATE);  % lines end in LF both ways: the firmware's, and writeline's

name     = ['manual_op_pwm_test_' char(started, 'yyyy-MM-dd''T''HH-mm-ss')];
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
    error('pwm_manual_serial_logger:fopen', 'cannot open %s: %s', csv_file, msg);
end
close_file = onCleanup(@() fclose(file));

% the figure is saved when the logger stops: on Ctrl+C, or an error, by onCleanup; on closing it,
% by its CloseRequestFcn, before it goes
plt.fig.CloseRequestFcn = @(fig, ~) close_figure(fig, fig_file);
save_fig = onCleanup(@() save_figure(plt.fig, fig_file));

% the duty box only comes now: its button holds on to the port, which is only let go when the
% figure is saved, so it needs the onCleanup above to close with the logger
plt = make_duty_box(plt, port, DUTY_MAX);

% on the board, RTS drives EN and DTR drives GPIO0. A pulse on RTS alone reboots the chip into the
% firmware, as esptool does after an upload, and leaves both lines deasserted, the idle state that
% keeps it running
setDTR(port, false);   % GPIO0 high: boot the firmware, not the download mode
setRTS(port, true);    % EN low: chip held in reset
pause(0.1);
flush(port, 'input');  % the bytes that arrived before the reset
setRTS(port, false);   % EN high: chip boots

fprintf(file, '# logger: %s, %s at %d baud; %s: means of the last %d, %d and %d samples of T_C, Ta_C and T_C - Ta_C\n', ...
        char(started, 'yyyy-MM-dd HH:mm:ss'), PORT, BAUD_RATE, strrep(AVG_HEADER, ',', ', '), N_T, N_TA, N_T);
fprintf('logging %s into %s; Ctrl+C or closing the figure stops\n', PORT, csv_file);

while isvalid(plt.fig)
    % '' also when Timeout (10 s) runs out before a whole line, since readline then returns []
    rx_line = char(readline(port));
    rx_line = regexprep(rx_line, '[^\x20-\x7E]', '');  % CR, and any noise a reset leaves on the line
    if isempty(rx_line)
        continue
    end

    % lines that start with '#' and CSV rows, made of letters, digits and _ . , - alone, go in as
    % they are, but for the moving averages after the header and the rows. Anything else, like the
    % boot ROM's lines after a reset or a panic dump, goes in as a comment, so the file still parses
    % and the event stays on record
    if rx_line(1) ~= '#' && isempty(regexp(rx_line, '^[\w.,-]+$', 'once'))
        rx_line = sprintf('# %s', rx_line);
    end

    [plt, log_line] = handle_row(plt, rx_line, DUTY_FULL);
    fprintf(file, '%s\n', log_line);
    fprintf('%s\n', log_line);
end
end


function plt = make_plot(csv_header, avg_header, n_t, n_ta)
% figure with the three axes the test is watched on: the temperatures, how far above the room the
% heater keeps the load, and the duty it holds the heater at
plt.fig = figure('Name', 'Malha aberta - duty manual', 'NumberTitle', 'off');
theme(plt.fig, "light")
plt.tiles = tiledlayout(plt.fig, 3, 1, 'TileSpacing', 'compact');

plt.ax_t   = nexttile(plt.tiles);
plt.y      = animatedline(plt.ax_t, 'Color', 'r', 'LineWidth', 1.2, 'DisplayName', 'T_C');
plt.ta     = animatedline(plt.ax_t, 'Color', [0 0.45 0.74], 'DisplayName', 'T_a');
plt.y_avg  = make_average(plt.ax_t, plt.y.Color, n_t, 'left', 'T_C');
plt.ta_avg = make_average(plt.ax_t, plt.ta.Color, n_ta, 'right', 'T_a');
grid(plt.ax_t, 'on'), ylabel(plt.ax_t, 'temperatura [°C]')

plt.ax_dt  = nexttile(plt.tiles);
plt.dt     = animatedline(plt.ax_dt, 'Color', [0.64 0.08 0.18], 'LineWidth', 1.2);
plt.dt_avg = make_average(plt.ax_dt, plt.dt.Color, n_t, 'left', 'T_C - T_a');
grid(plt.ax_dt, 'on'), ylabel(plt.ax_dt, 'T_C - T_a [°C]')

% above the axes, where it covers no curve, whether the load heats up or cools down: the curves of
% the temperatures and the dashed lines of both axes, in two rows, the load's and the room's
lgd = legend(plt.ax_t, [plt.y plt.ta plt.y_avg.line plt.ta_avg.line plt.dt_avg.line], 'NumColumns', 3);
lgd.Layout.Tile = 'north';

plt.ax_u = nexttile(plt.tiles);
plt.u    = animatedline(plt.ax_u, 'Color', [0.85 0.33 0.1], 'LineWidth', 1.2);
grid(plt.ax_u, 'on'), ylabel(plt.ax_u, 'duty cycle (16b)'), xlabel(plt.ax_u, 'tempo [s]')
% the three axes get the same t, so their x limits follow the data together (linkaxes would freeze
% them at the [0 1] they have before the first point)

plt.csv_header = csv_header;
plt.avg_header = avg_header;
plt.n_cols     = numel(strsplit(csv_header, ','));
plt.duty       = NaN;   % duty of the last row: where it changes, the duty steps
plt.duty_top   = 0;     % the highest duty so far, which sets the top of its axes
end


function avg = make_average(ax, color, n, label_side, of)
% moving average of the last n samples of the curve named of, drawn on its axes as a dashed
% horizontal line of its color, with the mean written above it on label_side ('left' or 'right'),
% and named in the legend. The line shows up with the first sample. The label of T_C, or of T_C - Ta,
% goes on the left, over the oldest samples, which stay below the mean as the load heats up: on
% the right, the curve runs into the line. The label of Ta goes on the right, under T. Under the
% line of Ta it could fall off the axes
avg.line   = yline(ax, 0, '--', 'Color', color, 'LineWidth', 1, 'LabelHorizontalAlignment', label_side, ...
                   'DisplayName', average_name(n, of), 'Visible', 'off');
avg.of     = of;            % the curve's name, in the legend
avg.window = zeros(1, n);   % the last n samples, in a ring
avg.count  = 0;             % samples so far
avg.mean   = NaN;           % of the last n samples, or of all of them while there are fewer
end


function plt = make_duty_box(plt, port, duty_max)
% the strip below the axes where a duty is typed and sent to the firmware: a box, the Enviar button
% and a line with the last duty sent, or the firmware's reply to it
STRIP_PX = 36;   % height of the strip, whose controls keep their size in pixels as the figure is resized

uicontrol(plt.fig, 'Style', 'text', 'String', 'duty [contagens]:', 'HorizontalAlignment', 'right', ...
          'Position', [10 8 140 20]);
duty_box   = uicontrol(plt.fig, 'Style', 'edit', 'Position', [155 6 70 24]);
plt.status = uicontrol(plt.fig, 'Style', 'text', 'HorizontalAlignment', 'left', 'Position', [300 8 900 20], ...
                       'String', sprintf('digite um inteiro de 0 a %d e clique em Enviar', duty_max));
% only the button sends: the box alone would also send when it just loses focus
uicontrol(plt.fig, 'Style', 'pushbutton', 'String', 'Enviar', 'Position', [230 6 60 24], ...
          'Callback', @(~, ~) send_duty(duty_box, plt.status, port, duty_max));

% the axes take the rest of the figure, above the strip
plt.fig.SizeChangedFcn = @(fig, ~) fit_tiles(fig, plt.tiles, STRIP_PX);
fit_tiles(plt.fig, plt.tiles, STRIP_PX);
end


function fit_tiles(fig, tiles, strip_px)
% keeps the axes above the strip of the duty box, which is strip_px high whatever the figure's size
h = max(fig.Position(4), 2*strip_px);
tiles.OuterPosition = [0 strip_px/h 1 1 - strip_px/h];
end


function send_duty(duty_box, status, port, duty_max)
% callback of the Enviar button: sends the duty in the box to the firmware, as a line of its own, if
% it is a whole number of counts the PWM takes. The firmware's reply then replaces the line this
% leaves beside the button
txt = strtrim(duty_box.String);
if isempty(regexp(txt, '^\d+$', 'once')) || str2double(txt) > duty_max
    status.String = sprintf('"%s" não é um duty: digite um inteiro de 0 a %d', txt, duty_max);
    return
end
duty = sprintf('%d', str2double(txt));   % without leading zeros, which the firmware counts in its line length
writeline(port, duty);
status.String = sprintf('enviado: %s; esperando a confirmação da ESP', duty);
end


function [plt, log_line] = handle_row(plt, rx_line, duty_full)
% adds one CSV row of the firmware to the plot, and returns the line the CSV gets for it: the row
% with its moving averages after it, the header with their names after it, any other line as it
% is. Comments and warnings are skipped, but for the firmware's replies to a duty sent, which go
% beside the duty box
log_line = rx_line;
if isempty(rx_line)
    return
end
if rx_line(1) == '#'
    % '# duty: ...' confirms a duty, '# W duty: ...' turns one down
    reply = regexp(rx_line, '^# (?:W )?duty: (.*)$', 'tokens', 'once');
    if isvalid(plt.status) && ~isempty(reply)
        plt.status.String = ['ESP: ' reply{1}];
    end
    return
end
if startsWith(rx_line, 't_s,')
    if strcmp(rx_line, plt.csv_header)
        log_line = [rx_line ',' plt.avg_header];
    else
        warning('pwm_manual_serial_logger:csv_header', ...
                'the firmware sends the columns %s, not %s: its rows are not plotted', rx_line, plt.csv_header);
    end
    return
end
v = sscanf(rx_line, '%f,');   % the format repeats over the whole row
if numel(v) ~= plt.n_cols
    return   % a row cut short by a reset, or one of another firmware
end
c = num2cell(v);
[t, duty, y, ta] = c{:};

plt.y_avg  = add_sample(plt.y_avg,  y);
plt.ta_avg = add_sample(plt.ta_avg, ta);
plt.dt_avg = add_sample(plt.dt_avg, y - ta);
log_line = sprintf('%s,%.2f,%.2f,%.2f', rx_line, plt.y_avg.mean, plt.ta_avg.mean, plt.dt_avg.mean);
if ~isvalid(plt.fig)
    return   % the figure was closed: the row still goes in the CSV
end

addpoints(plt.y,  t, y);
addpoints(plt.ta, t, ta);
addpoints(plt.dt, t, y - ta);

% the heater is held at the duty of a row from its t until the next row's, so the duty steps at the
% t of the first row with a new one, and the new one is named there
if duty ~= plt.duty
    if ~isnan(plt.duty)
        addpoints(plt.u, t, plt.duty);
    end
    text(plt.ax_u, t, duty, sprintf(' %d', duty), 'VerticalAlignment', 'bottom');
    plt.duty     = duty;
    plt.duty_top = max(plt.duty_top, duty);
    ylim(plt.ax_u, [0 max(1.3*plt.duty_top, 1)])   % room above the highest duty for its name
end
addpoints(plt.u, t, duty);

show_average(plt.y_avg);
show_average(plt.ta_avg);
show_average(plt.dt_avg);
title(plt.ax_t, sprintf('t = %.0f s  |  T_C = %.2f °C  |  T_a = %.2f °C  |  T_C - T_a = %.2f °C  |  duty = %d (%.1f %%)', ...
                        t, y, ta, y - ta, duty, 100*duty/duty_full))
drawnow limitrate
end


function avg = add_sample(avg, x)
% adds the sample x to the moving average avg: movmean(x, [n-1 0]), one sample at a time
n         = numel(avg.window);
avg.count = avg.count + 1;
avg.window(mod(avg.count - 1, n) + 1) = x;
avg.mean  = mean(avg.window(1:min(avg.count, n)));
end


function show_average(avg)
% moves the dashed line of the moving average avg to its mean, writes the mean on it, and says in
% the legend how many samples the mean is of
set(avg.line, 'Value', avg.mean, 'Visible', 'on', 'Label', sprintf('%.2f °C', avg.mean), ...
    'DisplayName', average_name(min(avg.count, numel(avg.window)), avg.of))
end


function name = average_name(n, of)
% the legend entry of a moving average of the last n samples of the curve named of
name = sprintf('média das últimas %d amostras de %s', n, of);
end


function save_figure(fig, fig_file)
% saves the figure, if it is still open. Its callbacks go back to the defaults first:
% the .fig keeps them, and one to a function of this file would leave the figure, when opened
% again, unable to close. It also makes closing the figure afterwards just close it. The duty box
% goes too, and the axes take the whole figure back: its button holds on to the serial port, which
% has to close along with the logger
if ~isvalid(fig)
    return
end
fig.CloseRequestFcn = 'closereq';
fig.SizeChangedFcn  = '';
delete(findall(fig, 'Type', 'uicontrol'));
set(findall(fig, 'Type', 'tiledlayout'), 'OuterPosition', [0 0 1 1]);
savefig(fig, fig_file);
fprintf('figure saved to %s\n', fig_file);
end


function close_figure(fig, fig_file)
% CloseRequestFcn of the figure: saves it before it goes
save_figure(fig, fig_file);
delete(fig);
end
