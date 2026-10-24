function cl_serial_logger(replay_file)
% cl_serial_logger.m
% closed loop test of the anti-windup PI under the three disturbances of the cooler, which main.cpp
% runs in turn, one per period of the reference: none, constant and triangular. Writes each line
% the ESP32 sends over the serial port to a new CSV file in csv/, next to this one, as soon as it
% arrives, echoes it to the command window and plots R, T, Ta, the PWM duty and the cooler's duty W
% in real time, marking where each test starts. Ctrl+C, or closing the figure, stops it and saves
% the figure in figures/, next to csv/.
%
%   cl_serial_logger              logs and plots the board, live
%   cl_serial_logger(csv_file)    replays a CSV logged before: plots it, nothing is written
%
% - the CSV and the figure are named after the start time, cl_response_<yyyy-MM-ddTHH-mm-ss>, with
%   the extensions .csv and .fig: the date and the 'T' of ISO 8601, with '-' in place of the ':'
%   Windows doesn't allow in file names
% - starting the logger reboots the board, so the capture begins at the firmware's CSV header,
%   and the test (integrator empty, square wave reference from its low level, cooler off) starts
%   over with it
% - only one program at a time can hold the port: close the PlatformIO monitor before starting
%   the logger, and stop the logger before an upload
%
% a function rather than a script: onCleanup only runs when a function exits, and that is what
% lets Ctrl+C still close the file and save the figure

PORT       = 'COM3';
BAUD_RATE  = 115200;
DUTY_FULL  = 2^16;   % 16 bit PWM: duty_cycle and w_counts are in counts, and counts / DUTY_FULL = duty cycle
CSV_HEADER = 't_s,R_C,T_C,Ta_C,e_C,u,duty_cycle,I,saturated,w_counts,w_mode';   % the firmware's columns

replay = nargin > 0;

plt = make_plot(replay, CSV_HEADER);

if replay
    rx_lines = readlines(replay_file);
    for i = 1:numel(rx_lines)
        plt = handle_row(plt, char(rx_lines(i)), DUTY_FULL);
    end
    drawnow
    return
end

started  = datetime('now');
name     = ['cl_response_' char(started, 'yyyy-MM-dd''T''HH-mm-ss')];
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
    error('cl_serial_logger:fopen', 'cannot open %s: %s', csv_file, msg);
end
close_file = onCleanup(@() fclose(file));

port = serialport(PORT, BAUD_RATE);  % lines sent by the firmware end in LF by default

% the figure is saved when the logger stops: on Ctrl+C, or an error, by onCleanup; on closing it,
% by its CloseRequestFcn, before it goes. Only from here on, so a port that can't be opened leaves
% no figure behind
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
    % they are. Anything else, like the boot ROM's lines after a reset or a panic dump, goes in as
    % a comment, so the file still parses and the event stays on record
    if rx_line(1) ~= '#' && isempty(regexp(rx_line, '^[\w.,-]+$', 'once'))
        rx_line = sprintf('# %s', rx_line);
    end

    fprintf(file, '%s\n', rx_line);
    fprintf('%s\n', rx_line);
    plt = handle_row(plt, rx_line, DUTY_FULL);
end
end


function plt = make_plot(replay, csv_header)
% figure with the two axes the test is watched on: temperatures, and the actuators
plt.fig = figure('Name', 'PI anti-windup - malha fechada', 'NumberTitle', 'off');
theme(plt.fig, "light")
tiles = tiledlayout(plt.fig, 2, 1, 'TileSpacing', 'compact');

plt.ax_t = nexttile(tiles);
plt.r    = animatedline(plt.ax_t, 'Color', 'k', 'LineWidth', 1.2, 'DisplayName', 'R');
plt.y    = animatedline(plt.ax_t, 'Color', 'r', 'LineWidth', 1.2, 'DisplayName', 'T');
plt.ta   = animatedline(plt.ax_t, 'Color', [0 0.45 0.74], 'DisplayName', 'Ta');
grid(plt.ax_t, 'on'), ylabel(plt.ax_t, 'R, T, Ta [ºC]')
legend(plt.ax_t, 'Location', 'southeast')

plt.ax_u = nexttile(tiles);
plt.u    = animatedline(plt.ax_u, 'Color', [0.6 0.6 0.6], 'DisplayName', 'u (sem saturação)');
plt.us   = animatedline(plt.ax_u, 'Color', [0.85 0.33 0.1], 'LineWidth', 1.2, 'DisplayName', 'duty aplicado');
% W is a duty cycle too, at the same % scale as the heater's
plt.w    = animatedline(plt.ax_u, 'Color', [0.3 0.75 0.93], 'LineStyle', '--', 'LineWidth', 1.2, ...
                        'DisplayName', 'W: duty do cooler');
grid(plt.ax_u, 'on'), ylabel(plt.ax_u, 'duty [%]'), xlabel(plt.ax_u, 'Tempo [s]')
ylim(plt.ax_u, [-10 110])   % u beyond the PWM scale is clipped on screen, the CSV keeps its value
legend(plt.ax_u, 'Location', 'southeast')
% both axes get the same t, so their x limits follow the data together (linkaxes would freeze them
% at the [0 1] they have before the first point)

plt.csv_header = csv_header;
plt.n_cols     = numel(strsplit(csv_header, ','));
% names of the tests, by w_mode: 0, 1 and 2. read_cooler adds the parameters of W the firmware
% announces, one per line, so the names fit in the stretch of each test
plt.tests  = {'sem perturbação', 'W constante', 'W triangular'};
plt.w_mode = NaN;   % w_mode of the last row: where it changes, a test starts
plt.replay = replay;
end


function plt = read_cooler(plt, rx_line)
% reads the line the firmware announces its cooler with, before the CSV header, and adds the
% parameters of W to the names of the tests; any other line is left alone
%   '# cooler: 33 Hz PWM; w_mode 0 = off, 1 = constant 50.0 %, 2 = triangular 50.0 +/- 25.0 %, period 64.0 s; one mode per 800 s period of R'
v = sscanf(rx_line, '# cooler: %f Hz PWM; w_mode 0 = off, 1 = constant %f %%, 2 = triangular %f +/- %f %%, period %f');
if numel(v) ~= 5
    return
end
plt.tests(2:3) = {{'W constante', sprintf('%g %%', v(2))}, ...
                  {'W triangular', sprintf('%g \\pm %g %%', v(3), v(4)), sprintf('T_W = %g s', v(5))}};
end


function plt = handle_row(plt, rx_line, duty_full)
% adds one CSV row of the firmware to the plot, marking where a test starts. Comments and warnings
% are skipped, but for the line the firmware announces its cooler with
if isempty(rx_line) || ~isvalid(plt.fig)
    return
end
if rx_line(1) == '#'
    plt = read_cooler(plt, rx_line);
    return
end
if startsWith(rx_line, 't_s,')
    if ~strcmp(rx_line, plt.csv_header)
        warning('cl_serial_logger:csv_header', ...
                'the firmware sends the columns %s, not %s: its rows are not plotted', rx_line, plt.csv_header);
    end
    return
end
v = sscanf(rx_line, '%f,');   % the format repeats over the whole row
if numel(v) ~= plt.n_cols
    return   % a row cut short by a reset, or one of another firmware
end
c = num2cell(v);
[t, r, y, ta, ~, u, duty, ~, saturated, w, w_mode] = c{:};   % the columns of the CSV header

if w_mode ~= plt.w_mode && ismember(w_mode, 0:numel(plt.tests) - 1)
    plt.w_mode = w_mode;
    % dotted lines across both axes, out of the legends. The test is named on the temperatures',
    % halfway up: between Ta and T, where the plot is empty once T has first reached R
    xline(plt.ax_t, t, ':', plt.tests{w_mode + 1}, 'LabelOrientation', 'horizontal', ...
          'LabelVerticalAlignment', 'middle', 'HandleVisibility', 'off');
    xline(plt.ax_u, t, ':', 'HandleVisibility', 'off');
end

addpoints(plt.r,  t, r);
addpoints(plt.y,  t, y);
addpoints(plt.ta, t, ta);
addpoints(plt.u,  t, 100*u/duty_full);
addpoints(plt.us, t, 100*duty/duty_full);
addpoints(plt.w,  t, 100*w/duty_full);

sat_txt = '';
if saturated
    sat_txt = '  |  SATURADO';
end
title(plt.ax_t, sprintf('t = %.0f s  |  R = %.1f ºC  |  T = %.2f ºC  |  Ta = %.2f ºC  |  duty = %.1f %%  |  W = %.1f %%%s', ...
                        t, r, y, ta, 100*duty/duty_full, 100*w/duty_full, sat_txt))

if ~plt.replay
    drawnow limitrate
end
end


function save_figure(fig, fig_file)
% saves the figure of a live run, if it is still open. Its CloseRequestFcn goes back to the default
% first: the .fig keeps it, and a callback to a function of this file would leave the figure, when
% opened again, unable to close. It also makes closing the figure afterwards just close it
if ~isvalid(fig)
    return
end
fig.CloseRequestFcn = 'closereq';
savefig(fig, fig_file);
fprintf('figure saved to %s\n', fig_file);
end


function close_figure(fig, fig_file)
% CloseRequestFcn of the figure during a live run: saves it before it goes
save_figure(fig, fig_file);
delete(fig);
end
