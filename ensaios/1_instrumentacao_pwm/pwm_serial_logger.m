function pwm_serial_logger
% serial_logger.m
% open loop test of main_pwm.cpp: writes each line the ESP32 sends over the serial port to a new
% CSV file in csv/, next to this one, as soon as it arrives, echoes it to the command window and
% plots T_C, Ta and the duty in real time. Ctrl+C, or closing the figure, stops it and saves the
% figure in figures/, next to csv/.
%
% - the CSV and the figure are named after the start time, ol_pwm_test_<yyyy-MM-ddTHH-mm-ss>, with
%   the extensions .csv and .fig: the date and the 'T' of ISO 8601, with '-' in place of the ':'
%   Windows doesn't allow in file names
% - starting the logger reboots the board, so the capture begins at the firmware's banner and
%   CSV header, and the test starts over along with it
% - only one program at a time can hold the port: close the PlatformIO monitor before starting
%   the logger, and stop the logger before an upload
%
% a function rather than a script: onCleanup only runs when a function exits, and that is what
% lets Ctrl+C still close the file and save the figure

PORT       = 'COM3';
BAUD_RATE  = 115200;
CSV_HEADER = 't_s,duty_counts,duty_bin,duty_pct,T_C,Ta_C,dT_C,slope_C_per_min,plateau';   % the firmware's columns

started = datetime('now');
% the port is opened before anything is written, so one that can't be opened (held by the
% PlatformIO monitor, say) leaves no empty CSV or figure behind
port    = serialport(PORT, BAUD_RATE);  % lines sent by the firmware end in LF by default

name     = ['ol_pwm_test_' char(started, 'yyyy-MM-dd''T''HH-mm-ss')];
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
    error('serial_logger:fopen', 'cannot open %s: %s', csv_file, msg);
end
close_file = onCleanup(@() fclose(file));

% the figure is saved when the logger stops: on Ctrl+C, or an error, by onCleanup; on closing it,
% by its CloseRequestFcn, before it goes
plt = make_plot(CSV_HEADER);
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

    % the firmware only sends lines that start with '#' and CSV rows, made of letters, digits and
    % _ . , - alone. Anything else, like the boot ROM's lines after a reset or a panic dump, goes
    % in as a comment, so the file still parses and the event stays on record
    if rx_line(1) ~= '#' && isempty(regexp(rx_line, '^[\w.,-]+$', 'once'))
        rx_line = sprintf('# %s', rx_line);
    end

    fprintf(file, '%s\n', rx_line);
    fprintf('%s\n', rx_line);
    plot_row(plt, rx_line);
end
end


function plt = make_plot(csv_header)
% figure of the test: T_C and Ta on the left axis and the duty, in steps, on the right, against the
% time in minutes. The curves get the firmware's rows as they arrive
plt.fig = figure('Name', 'Malha aberta - degraus de duty', 'NumberTitle', 'off');
theme(plt.fig, "light")
ax = axes(plt.fig);

yyaxis(ax, 'left')
temps  = plot(ax, NaN, NaN, NaN, NaN);   % in this side's color, T_C solid and Ta dashed
plt.y  = temps(1);
plt.ta = temps(2);
ylabel(ax, 'temperatura [°C]')

yyaxis(ax, 'right')
plt.duty = stairs(ax, NaN, NaN);
ylabel(ax, 'duty cycle (16b)')

xlabel(ax, 'tempo [min]')
legend(ax, 'T_C', 'T_a', 'duty cycle')
grid(ax, 'on')
set([temps; plt.duty], 'XData', [], 'YData', [])   % the curves start empty: plot makes none without a point

plt.csv_header = csv_header;
plt.n_cols     = numel(strsplit(csv_header, ','));
end


function plot_row(plt, rx_line)
% adds one CSV row of the firmware to the curves. Comments, the header and rows of another length
% are skipped
if rx_line(1) == '#' || ~isvalid(plt.fig)
    return   % a comment, or the figure was closed: the line still went in the CSV
end
if startsWith(rx_line, 't_s,')
    if ~strcmp(rx_line, plt.csv_header)
        warning('serial_logger:csv_header', ...
                'the firmware sends the columns %s, not %s: its rows are not plotted', rx_line, plt.csv_header);
    end
    return
end
v = sscanf(rx_line, '%f,');   % the format repeats over the whole row, and duty_bin reads as a number
if numel(v) ~= plt.n_cols
    return   % a row cut short by a reset, or one of another firmware
end
t = v(1)/60;   % in minutes
% t_s, duty_counts, T_C and Ta_C are the 1st, 2nd, 5th and 6th columns
set(plt.y,    'XData', [plt.y.XData t],    'YData', [plt.y.YData v(5)])
set(plt.ta,   'XData', [plt.ta.XData t],   'YData', [plt.ta.YData v(6)])
set(plt.duty, 'XData', [plt.duty.XData t], 'YData', [plt.duty.YData v(2)])
drawnow limitrate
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
