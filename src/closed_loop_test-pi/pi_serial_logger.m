function pi_serial_logger(replay_file)
% pi_serial_logger.m
% closed loop test of the anti-windup PI (firmware main.cpp, env pi_control): writes each line the
% ESP32 sends over the serial port to a new CSV file next to this one, as soon as it arrives, echoes
% it to the command window and plots R, T, Ta and the PWM duty in real time. Ctrl+C, or closing the
% figure, stops it.
%
%   pi_serial_logger              logs and plots the board, live
%   pi_serial_logger(csv_file)    replays a CSV logged before: plots it, nothing is written
%
% - the file is named after the start time, pi_response_<yyyy-MM-ddTHH-mm-ss>.csv: the date and
%   the 'T' of ISO 8601, with '-' in place of the ':' Windows doesn't allow in file names
% - starting the logger reboots the board, so the capture begins at the firmware's CSV header,
%   and the test (integrator empty, square wave reference from its low level) starts over with it
% - only one program at a time can hold the port: close the PlatformIO monitor before starting
%   the logger, and stop the logger before an upload
%
% a function rather than a script: onCleanup only runs when a function exits, and that is what
% lets Ctrl+C still close the file

PORT      = 'COM3';
BAUD_RATE = 115200;
DUTY_FULL = 2^16;   % 16 bit PWM: duty_counts / DUTY_FULL = duty cycle

replay = nargin > 0;

% CSV columns of the firmware: t_s,R_C,T_C,Ta_C,e_C,u,duty_counts,I,saturated
plt = make_plot(replay);

if replay
    rx_lines = readlines(replay_file);
    for i = 1:numel(rx_lines)
        handle_row(plt, char(rx_lines(i)), DUTY_FULL);
    end
    drawnow
    return
end

started  = datetime('now');
here     = fileparts(mfilename('fullpath'));
csv_file = fullfile(here, ['pi_response_' char(started, 'yyyy-MM-dd''T''HH-mm-ss') '.csv']);

% 'a' flushes after every write ('A' would not), so the file on disk keeps up with the port; and
% two starts within the same second append to one file instead of overwriting it
[file, msg] = fopen(csv_file, 'a');
if file < 0
    error('pi_serial_logger:fopen', 'cannot open %s: %s', csv_file, msg);
end
close_file = onCleanup(@() fclose(file));

port = serialport(PORT, BAUD_RATE);  % lines sent by the firmware end in LF by default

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
    handle_row(plt, rx_line, DUTY_FULL);
end
end


function plt = make_plot(replay)
% figure with the two axes the test is watched on: temperatures, and the actuator
plt.fig = figure('Name', 'PI anti-windup - malha fechada', 'NumberTitle', 'off');
theme(plt.fig, "light")
tiles = tiledlayout(plt.fig, 2, 1, 'TileSpacing', 'compact');

plt.ax_t = nexttile(tiles);
plt.r    = animatedline(plt.ax_t, 'Color', 'k', 'LineWidth', 1.2, 'DisplayName', 'R');
plt.y    = animatedline(plt.ax_t, 'Color', 'r', 'LineWidth', 1.2, 'DisplayName', 'T');
plt.ta   = animatedline(plt.ax_t, 'Color', [0 0.45 0.74], 'DisplayName', 'Ta');
grid(plt.ax_t, 'on'), ylabel(plt.ax_t, 'R, T, Ta / ºC')
legend(plt.ax_t, 'Location', 'southeast')

plt.ax_u = nexttile(tiles);
plt.u    = animatedline(plt.ax_u, 'Color', [0.6 0.6 0.6], 'DisplayName', 'u (sem saturação)');
plt.us   = animatedline(plt.ax_u, 'Color', [0.85 0.33 0.1], 'LineWidth', 1.2, 'DisplayName', 'duty aplicado');
grid(plt.ax_u, 'on'), ylabel(plt.ax_u, 'duty / %'), xlabel(plt.ax_u, 'Tempo / s')
ylim(plt.ax_u, [-10 110])   % u beyond the PWM scale is clipped on screen, the CSV keeps its value
legend(plt.ax_u, 'Location', 'southeast')
% both axes get the same t, so their x limits follow the data together (linkaxes would freeze them
% at the [0 1] they have before the first point)

plt.replay = replay;
end


function handle_row(plt, rx_line, duty_full)
% adds one CSV row of the firmware to the plot; the header, comments and warnings are skipped
if isempty(rx_line) || rx_line(1) == '#' || ~isvalid(plt.fig)
    return
end
v = sscanf(rx_line, '%f,%f,%f,%f,%f,%f,%f,%f,%f');
if numel(v) ~= 9
    return   % the header line, or a row cut short by a reset
end
[t, r, y, ta, ~, u, duty, ~, saturated] = deal(v(1), v(2), v(3), v(4), v(5), v(6), v(7), v(8), v(9));

addpoints(plt.r,  t, r);
addpoints(plt.y,  t, y);
addpoints(plt.ta, t, ta);
addpoints(plt.u,  t, 100*u/duty_full);
addpoints(plt.us, t, 100*duty/duty_full);

sat_txt = '';
if saturated
    sat_txt = '  |  SATURADO';
end
title(plt.ax_t, sprintf('t = %.0f s  |  R = %.1f ºC  |  T = %.2f ºC  |  Ta = %.2f ºC  |  duty = %.1f %%%s', ...
                        t, r, y, ta, 100*duty/duty_full, sat_txt))

if ~plt.replay
    drawnow limitrate
end
end
