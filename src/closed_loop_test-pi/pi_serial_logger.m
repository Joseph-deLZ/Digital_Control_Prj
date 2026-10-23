function pi_serial_logger(replay_file)
% pi_serial_logger.m
% closed loop test of the anti-windup PI: writes each line the ESP32 sends over the serial port to a
% new CSV file in csv/, next to this one, as soon as it arrives, echoes it to the command window and
% plots R, T, Ta and the PWM duty in real time, plus the cooler's duty W when the firmware drives
% one. Ctrl+C, or closing the figure, stops it.
%
%   pi_serial_logger              logs and plots the board, live
%   pi_serial_logger(csv_file)    replays a CSV logged before: plots it, nothing is written
%
% - DISTURBANCE, set before every live run, is the test the firmware on the board runs:
%     'without'  no disturbance                         main.cpp                env esp32doit-devkit-v1
%     'const'    cooler at a constant duty cycle W0     main_cooler.cpp         env cooler_test
%     'triang'   cooler on a triangular wave around W0  main_cooler_triang.cpp  env cooler_triang_test
%   it names the file. W is plotted from what the firmware says of its cooler: the '# cooler:' line,
%   and for the triangular wave the w_counts column; a DISTURBANCE that doesn't match the board
%   raises a warning
% - the file is named after the start time and the test,
%   cl_response_<yyyy-MM-ddTHH-mm-ss>_<DISTURBANCE>_W.csv: the date and the 'T' of ISO 8601, with
%   '-' in place of the ':' Windows doesn't allow in file names
% - starting the logger reboots the board, so the capture begins at the firmware's CSV header,
%   and the test (integrator empty, square wave reference from its low level) starts over with it
% - only one program at a time can hold the port: close the PlatformIO monitor before starting
%   the logger, and stop the logger before an upload
%
% a function rather than a script: onCleanup only runs when a function exits, and that is what
% lets Ctrl+C still close the file

% the test on the board (see above), set before every live run: 'without', 'const' or 'triang'
DISTURBANCE = 'triang';

PORT      = 'COM3';
BAUD_RATE = 115200;
DUTY_FULL = 2^16;   % 16 bit PWM: duty_counts / DUTY_FULL = duty cycle

replay = nargin > 0;

% before the figure, the file and the port, so a run that can't be logged leaves nothing behind
if ~replay && ~ismember(DISTURBANCE, {'without', 'const', 'triang'})
    error('pi_serial_logger:disturbance', ...
          'DISTURBANCE = ''%s'': it must be ''without'', ''const'' or ''triang''', DISTURBANCE);
end

% CSV columns of the firmware: t_s,R_C,T_C,Ta_C,e_C,u,duty_counts,I,saturated, and main_cooler_triang.cpp
% adds w_counts, the cooler's duty
plt = make_plot(replay);

if replay
    rx_lines = readlines(replay_file);
    for i = 1:numel(rx_lines)
        plt = handle_row(plt, char(rx_lines(i)), DUTY_FULL);
    end
    drawnow
    return
end

started  = datetime('now');
here     = fileparts(mfilename('fullpath'));
csv_dir  = fullfile(here, 'csv');
if ~isfolder(csv_dir)
    mkdir(csv_dir);
end
csv_file = fullfile(csv_dir, ['cl_response_' char(started, 'yyyy-MM-dd''T''HH-mm-ss') '_' DISTURBANCE '_W.csv']);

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
    plt = handle_row(plt, rx_line, DUTY_FULL);

    % the firmware's header ends at the CSV header line, after the cooler firmwares have announced
    % their cooler: from then on the test the board runs is known
    if startsWith(rx_line, 't_s,') && ~strcmp(plt.board, DISTURBANCE)
        warning('pi_serial_logger:disturbance', ...
                'the board runs the ''%s'' test, not DISTURBANCE = ''%s'': %s is misnamed', ...
                plt.board, DISTURBANCE, csv_file);
    end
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

% what the firmware says of its cooler, set by add_cooler: the test it runs, the columns of its CSV
% rows, the line of W, and the level of a constant W
plt.board  = 'without';
plt.n_cols = 9;
plt.w      = [];
plt.w0     = [];
plt.replay = replay;
end


function plt = add_cooler(plt, rx_line)
% reads the line the cooler firmwares announce their cooler with, before the CSV header, and adds W
% to the plot; any other line is left alone
%   main_cooler.cpp:         '# cooler: constant duty cycle 50.0 % (32768 of 65535 counts), 33 Hz PWM'
%   main_cooler_triang.cpp:  '# cooler: triangular duty cycle 50.0 +/- 25.0 %, period 64.0 s, 33 Hz PWM'
w_const  = sscanf(rx_line, '# cooler: constant duty cycle %f');
w_triang = sscanf(rx_line, '# cooler: triangular duty cycle %f +/- %f %%, period %f');
if isscalar(w_const)
    plt.board = 'const';
    plt.w0    = w_const;
    name      = sprintf('W: duty do cooler (cte, %.1f %%)', w_const);
elseif numel(w_triang) == 3
    plt.board  = 'triang';
    plt.n_cols = 10;   % w_counts, the duty the cooler is at in each sample
    name       = sprintf('W: duty do cooler (%.1f \\pm %.1f %%, T_W = %.0f s)', w_triang);
else
    return
end
% on the duty axes: W is a duty cycle too, at the same % scale as the heater's
plt.w = animatedline(plt.ax_u, 'Color', [0.3 0.75 0.93], 'LineStyle', '--', 'LineWidth', 1.2, ...
                     'DisplayName', name);
end


function plt = handle_row(plt, rx_line, duty_full)
% adds one CSV row of the firmware to the plot. The header, comments and warnings are skipped, but
% for the line the firmware announces its cooler with, which adds W to the plot
if isempty(rx_line) || ~isvalid(plt.fig)
    return
end
if rx_line(1) == '#'
    if isempty(plt.w)   % a reboot of the board repeats the cooler's line
        plt = add_cooler(plt, rx_line);
    end
    return
end
v = sscanf(rx_line, '%f,%f,%f,%f,%f,%f,%f,%f,%f,%f');
if numel(v) ~= plt.n_cols
    return   % the header line, or a row cut short by a reset
end
[t, r, y, ta, ~, u, duty, ~, saturated] = deal(v(1), v(2), v(3), v(4), v(5), v(6), v(7), v(8), v(9));

addpoints(plt.r,  t, r);
addpoints(plt.y,  t, y);
addpoints(plt.ta, t, ta);
addpoints(plt.u,  t, 100*u/duty_full);
addpoints(plt.us, t, 100*duty/duty_full);
if plt.n_cols == 10
    addpoints(plt.w, t, 100*v(10)/duty_full);   % the triangular wave, as it was applied
elseif ~isempty(plt.w)
    addpoints(plt.w, t, plt.w0);
end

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
