function prj2_serial_logger(replay_file)
% prj2_serial_logger.m
% closed loop test of Prj2CDig (main_prj2.cpp, PlatformIO env prj2): state-space control with an
% integral channel, anti-windup and an observer of sinusoidal disturbances, on the one hour time line
% of Prj2CDig.slx. Writes each line the ESP32 sends over the serial port to a new CSV file in csv/,
% next to this one, as soon as it arrives, echoes it to the command window and plots, in real time:
%   - R, T, Ta and the T the observer estimated;
%   - the control before the saturation U, the duty applied, the estimated disturbance We and the
%     cooler's duty W, all in % of the PWM;
% marking where each test of the cooler starts. Once the test passes t = 3000 s it shows Mp, Tp, Tr
% and ts of the reference step at t = 2800 s and the ISE over 2100 < t < 3000 s, as the roteiro asks
% (steps 8 and 12). While the cooler is on its triangular wave, it also shows the amplitudes at w0 of
% Ta and of T - R over the last two periods of the wave: how much of the fan reaches the ambient
% sensor and the temperature. Ctrl+C, or closing the figure, stops it and saves the figure in figures/.
%
% It also logs main_prj2_triang.cpp (env prj2_triang), the triangular phase alone at a constant
% reference: same CSV columns, no reference step, so no Mp, Tp, Tr, ts or ISE.
%
%   prj2_serial_logger              logs and plots the board, live
%   prj2_serial_logger(csv_file)    replays a CSV logged before: plots it, nothing is written
%
% - the CSV and the figure are named after the start time, prj2_response_<yyyy-MM-ddTHH-mm-ss>
% - starting the logger reboots the board, so the capture begins at the firmware's CSV header, and
%   the test starts over with it
% - only one program at a time can hold the port: close the PlatformIO monitor before starting the
%   logger, and stop the logger before an upload
%
% a function rather than a script: onCleanup only runs when a function exits, and that is what lets
% Ctrl+C still close the file and save the figure

PORT       = 'COM3';
BAUD_RATE  = 115200;
DUTY_FULL  = 2^16;   % 16 bit PWM: U, duty_cycle, We and w_counts are in counts
CSV_HEADER = 't_s,R_C,T_C,Ta_C,Taf_C,u,U,duty_cycle,We,yhat_C,xi,saturated,w_counts,w_mode';   % the firmware's columns
T_STEP     = 2800;        % s, the reference step the metrics are measured on
T_ISE      = [2100 3000]; % s, the ISE window
% ts band: the roteiro asks ts < 100 s from the step at 2800 s (step 8), with the triangular disturbance on and
% attenuated to < 0.3 ºC, but does not say which band. A band narrower than the residual it allows (2 % of the
% 10 ºC step is 0.2 ºC) could never be met by a design that meets that spec, so the band is the 0.3 ºC itself
TS_BAND_C  = 0.3;         % ºC

replay = nargin > 0;

plt = make_plot(replay, CSV_HEADER, T_STEP, T_ISE);
plt.ts_band = TS_BAND_C;

if replay
    rx_lines = readlines(replay_file);
    for i = 1:numel(rx_lines)
        plt = handle_row(plt, char(rx_lines(i)), DUTY_FULL);
    end
    drawnow
    return
end

started  = datetime('now');
name     = ['prj2_response_' char(started, 'yyyy-MM-dd''T''HH-mm-ss')];
here     = fileparts(mfilename('fullpath'));
csv_dir  = fullfile(here, 'csv');
fig_dir  = fullfile(here, 'figures');
if ~isfolder(csv_dir), mkdir(csv_dir); end
if ~isfolder(fig_dir), mkdir(fig_dir); end
csv_file = fullfile(csv_dir, [name '.csv']);
fig_file = fullfile(fig_dir, [name '.fig']);

% 'a' flushes after every write, so the file on disk keeps up with the port
[file, msg] = fopen(csv_file, 'a');
if file < 0
    error('prj2_serial_logger:fopen', 'cannot open %s: %s', csv_file, msg);
end
close_file = onCleanup(@() fclose(file));

port = serialport(PORT, BAUD_RATE);  % lines sent by the firmware end in LF by default

% the figure is saved when the logger stops: on Ctrl+C, or an error, by onCleanup; on closing it, by
% its CloseRequestFcn, before it goes
plt.fig.CloseRequestFcn = @(fig, ~) close_figure(fig, fig_file);
save_fig = onCleanup(@() save_figure(plt.fig, fig_file));

% on the board, RTS drives EN and DTR drives GPIO0: a pulse on RTS alone reboots the chip into the
% firmware, as esptool does after an upload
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

    % lines that start with '#' and CSV rows go in as they are; anything else, like the boot ROM's
    % lines after a reset or a panic dump, goes in as a comment, so the file still parses
    if rx_line(1) ~= '#' && isempty(regexp(rx_line, '^[\w.,-]+$', 'once'))
        rx_line = sprintf('# %s', rx_line);
    end

    fprintf(file, '%s\n', rx_line);
    fprintf('%s\n', rx_line);
    plt = handle_row(plt, rx_line, DUTY_FULL);
end
end


function plt = make_plot(replay, csv_header, t_step, t_ise)
% figure with the two axes the test is watched on: temperatures, and the actuators
plt.fig = figure('Name', 'Prj2CDig - espaço de estados + observador de perturbações', 'NumberTitle', 'off');
theme(plt.fig, "light")
tiles = tiledlayout(plt.fig, 2, 1, 'TileSpacing', 'compact');

plt.ax_t = nexttile(tiles);
plt.r    = animatedline(plt.ax_t, 'Color', 'k', 'LineWidth', 1.2, 'DisplayName', 'R');
plt.y    = animatedline(plt.ax_t, 'Color', 'r', 'LineWidth', 1.2, 'DisplayName', 'T');
plt.yhat = animatedline(plt.ax_t, 'Color', [0.47 0.67 0.19], 'LineStyle', '--', 'DisplayName', 'T estimada');
plt.ta   = animatedline(plt.ax_t, 'Color', [0 0.45 0.74], 'DisplayName', 'Ta');
grid(plt.ax_t, 'on'), ylabel(plt.ax_t, 'R, T, Ta [ºC]')
legend(plt.ax_t, 'Location', 'southeast')

plt.ax_u = nexttile(tiles);
plt.u    = animatedline(plt.ax_u, 'Color', [0.6 0.6 0.6], 'DisplayName', 'U (sem saturação)');
plt.us   = animatedline(plt.ax_u, 'Color', [0.85 0.33 0.1], 'LineWidth', 1.2, 'DisplayName', 'duty aplicado');
plt.we   = animatedline(plt.ax_u, 'Color', [0.49 0.18 0.56], 'DisplayName', 'We: perturbação estimada');
plt.w    = animatedline(plt.ax_u, 'Color', [0.3 0.75 0.93], 'LineStyle', '--', 'LineWidth', 1.2, ...
                        'DisplayName', 'W: duty do cooler');
grid(plt.ax_u, 'on'), ylabel(plt.ax_u, 'duty [%]'), xlabel(plt.ax_u, 'Tempo [s]')
ylim(plt.ax_u, [-60 110])   % values beyond are clipped on screen, the CSV keeps them
legend(plt.ax_u, 'Location', 'southeast')

% the instants the metrics are measured on
xline(plt.ax_t, t_step, '-.', 'degrau', 'HandleVisibility', 'off');
xline(plt.ax_t, t_ise(1), ':', 'janela do ISE', 'HandleVisibility', 'off');
xline(plt.ax_t, t_ise(2), ':', 'HandleVisibility', 'off');

plt.csv_header = csv_header;
plt.n_cols     = numel(strsplit(csv_header, ','));
plt.tests      = {'cooler desligado', 'W constante', 'W triangular'};   % by w_mode: 0, 1 and 2
plt.w_mode     = NaN;   % w_mode of the last row: where it changes, a test starts
plt.replay     = replay;
plt.t_step     = t_step;
plt.t_ise      = t_ise;
plt.data       = zeros(0, 4);   % t, R, T, Ta: what the metrics are computed from
plt.w0         = 2*pi/64;       % rad/s, the frequency of the cooler's triangular wave (T_W = 64 s in the firmware)
plt.n_periodos = 2;             % periods of it the amplitudes at w0 are fitted over
plt.done       = false;         % metrics shown
end


function plt = handle_row(plt, rx_line, duty_full)
% adds one CSV row of the firmware to the plot, marking where a test starts. Comments are skipped
if isempty(rx_line) || ~isvalid(plt.fig) || rx_line(1) == '#'
    return
end
if startsWith(rx_line, 't_s,')
    if ~strcmp(rx_line, plt.csv_header)
        warning('prj2_serial_logger:csv_header', ...
                'the firmware sends the columns %s, not %s: its rows are not plotted', rx_line, plt.csv_header);
    end
    return
end
v = sscanf(rx_line, '%f,');   % the format repeats over the whole row
if numel(v) ~= plt.n_cols
    return   % a row cut short by a reset, or one of another firmware
end
c = num2cell(v);
[t, r, y, ta, ~, ~, U, duty, we, yhat, ~, saturated, w, w_mode] = c{:};   % the columns of the CSV header

if w_mode ~= plt.w_mode && ismember(w_mode, 0:numel(plt.tests) - 1)
    plt.w_mode = w_mode;
    xline(plt.ax_t, t, ':', plt.tests{w_mode + 1}, 'LabelOrientation', 'horizontal', ...
          'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
    xline(plt.ax_u, t, ':', 'HandleVisibility', 'off');
end

addpoints(plt.r,    t, r);
addpoints(plt.y,    t, y);
addpoints(plt.yhat, t, yhat);
addpoints(plt.ta,   t, ta);
addpoints(plt.u,    t, 100*U/duty_full);
addpoints(plt.us,   t, 100*duty/duty_full);
addpoints(plt.we,   t, 100*we/duty_full);
addpoints(plt.w,    t, 100*w/duty_full);
plt.data(end + 1, :) = [t r y ta];

sat_txt = '';
if saturated
    sat_txt = '  |  SATURADO';
end
if ~plt.done
    linha = sprintf('t = %.0f s  |  R = %.1f ºC  |  T = %.2f ºC  |  Ta = %.2f ºC  |  duty = %.1f %%  |  W = %.1f %%%s', ...
                    t, r, y, ta, 100*duty/duty_full, 100*w/duty_full, sat_txt);
    if w_mode == 2
        % with the triangular wave on: how much of it reaches Ta and T - R, over its last periods
        [a_ta, a_e] = amplitude_w0(plt.data, plt.w0, plt.n_periodos);
        linha = {linha, sprintf('amplitude em w0 nos últimos %d períodos do cooler:  Ta = %.2f ºC  |  T - R = %.2f ºC', ...
                                plt.n_periodos, a_ta, a_e)};
    end
    title(plt.ax_t, linha)
end

% the metrics, once the ISE window is over (only if the test has the reference step of main_prj2.cpp)
if ~plt.done && t >= plt.t_ise(2)
    plt.done = true;
    m = metricas(plt.data, plt.t_step, plt.t_ise, plt.ts_band);
    if isnan(m.t0)
        return
    end
    txt = sprintf('Degrau de %.0f s: Mp = %.1f %%  |  Tp = %.1f s  |  Tr = %.1f s  |  ts (±%.1f ºC) = %s  |  ISE (%g-%g s) = %.0f', ...
                  m.t0, m.Mp, m.Tp, m.Tr, plt.ts_band, fmt_ts(m), plt.t_ise, m.ISE);
    title(plt.ax_t, txt)
    fprintf('%s\n', txt);
end

if ~plt.replay
    drawnow limitrate
end
end


function [a_ta, a_e] = amplitude_w0(data, w0, n_periodos)
% amplitudes of the components at w0 of Ta and of T - R over the last n_periodos periods of the cooler, by least
% squares on a sine and a cosine at w0 plus a constant: the read noise, much larger sample to sample, averages out
t = data(:,1);
j = t >= t(end) - n_periodos*2*pi/w0;
if nnz(j) < 10
    a_ta = NaN;  a_e = NaN;
    return
end
tj = t(j);
M  = [ones(size(tj)) sin(w0*tj) cos(w0*tj)];
c  = M \ [data(j,4), data(j,3) - data(j,2)];
a_ta = hypot(c(2,1), c(3,1));
a_e  = hypot(c(2,2), c(3,2));
end


function m = metricas(data, t_step, t_ise, ts_band)
% Mp, Tp, Tr (10-90 %) and ts of the reference step closest to t_step, measured until the end of the
% ISE window, and the ISE (trapezoidal) over the window. ts: from the step to the last entry of T into
% R +/- ts_band (ºC) inside the window; Inf if T is outside the band at the window's end, which only
% says that ts is longer than the window (m.t_win, ~200 s)
t = data(:,1);  r = data(:,2);  y = data(:,3);

% the step is the first change of R from one sample before t_step on: the firmware samples at Ts,
% so R changes at the first sample after t_step
k0 = find(t >= t_step - 5 & [false; diff(r) ~= 0], 1);
if isempty(k0)
    m = struct('t0', NaN, 'Mp', NaN, 'Tp', NaN, 'Tr', NaN, 'ts', NaN, 'ISE', NaN);
    return
end
m.t0 = t(k0);
m.t_win = t_ise(2) - m.t0;
y0 = r(k0 - 1);  y1 = r(k0);
j  = t >= m.t0 & t < t_ise(2);
tj = t(j) - m.t0;  s = (y(j) - y0)/(y1 - y0);

[smax, kmax] = max(s);
m.Mp = (smax - 1)*100;
m.Tp = tj(kmax);
m.Tr = tj(find(s >= 0.9, 1)) - tj(find(s >= 0.1, 1));
if isempty(m.Tr), m.Tr = NaN; end
fora = abs(y(j) - y1) > ts_band;
if fora(end), m.ts = Inf; elseif any(fora), m.ts = tj(find(fora, 1, 'last') + 1); else, m.ts = 0; end

j = t >= t_ise(1) & t <= t_ise(2);
m.ISE = trapz(t(j), (r(j) - y(j)).^2);
end


function s = fmt_ts(m)
% ts as text: past the window it is only known to be longer than the window
if isinf(m.ts), s = sprintf('> %.0f s (não acomodou na janela)', m.t_win); else, s = sprintf('%.1f s', m.ts); end
end


function save_figure(fig, fig_file)
% saves the figure of a live run, if it is still open. Its CloseRequestFcn goes back to the default
% first: a callback to a function of this file would leave the figure, when opened again, unable to
% close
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
