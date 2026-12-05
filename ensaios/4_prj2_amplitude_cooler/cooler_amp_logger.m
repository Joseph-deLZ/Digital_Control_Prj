function [res, curva] = cooler_amp_logger(replay_file)
% cooler_amp_logger.m
% cooler amplitude test (main_cooler_amp.cpp, PlatformIO env cooler_amp_test): which center W0 and amplitude A of the
% cooler's triangular wave (period 64 s) move the temperature of the load by +/- 1 ºC around the operating point. The
% fan is not linear, so the same A moves T by different amounts at different W0: the test sweeps both.
% Logs the ESP32's CSV lines into csv/, next to this file, and plots, live:
%   - T, Ta and the operating point;
%   - the duty of the heater (closed loop in the holds, fixed in the steps) and of the cooler;
%   - for each finished step, how much T swings against A, one line per W0, with the +/- 1 ºC line.
% For each step, the last FIT_PERIODS periods of the wave are fitted by least squares with a straight line (the open
% loop drifts slowly) plus the harmonics 1..N_HARM of w0, which also averages out the read noise:
%   - swing   = half the peak to peak of the fitted periodic wave of T: the "+/- x ºC";
%   - amp_w0  = amplitude of the component of T at w0, the one the observer of Prj2 models (amp_2w0, amp_3w0: the next
%               harmonics, to see how far from a sinusoid the disturbance is).
% For each W0, the A of +/- 1 ºC is interpolated on the swing (and, for comparison, on amp_w0); if no A of that W0
% reaches it, it is extrapolated in proportion to the nearest step, and the report says so.
% The static cooling curve of the fan is the mean heater duty that holds REF_PO_C at each W0 (end of each hold).
%
%   cooler_amp_logger              logs and plots the board, live (Ctrl+C or closing the figure stops)
%   [res, curva] = cooler_amp_logger(csv_file)   replays a CSV logged before; returns the steps and the static curve
%
% Starting the logger reboots the board (RTS), so the test starts over with it. Only one program at a time can hold
% the port: close the PlatformIO monitor first.

PORT        = 'COM3';
BAUD_RATE   = 115200;
DUTY_FULL   = 2^16 - 1;
T_W         = 64;     % s, period of the cooler's wave
FIT_PERIODS = 3;      % last periods of each step that are fitted
N_HARM      = 5;      % harmonics of w0 in the fit
T_MEAN      = 300;    % s, end of each hold averaged for the static curve (T_MEAN_S of the firmware)
TARGET_C    = 1;      % ºC: the swing sought
TARGET2_C   = 0.5;    % ºC: a smaller swing, for a cooler moved away from the load (env cooler_amp_w50)
HEADER      = 't_s,phase,block,step,W0_pct,A_pct,R_C,T_C,Ta_C,duty_cycle,w_counts';
NCOL        = 11;

cfg = struct('T_W', T_W, 'FIT_PERIODS', FIT_PERIODS, 'N_HARM', N_HARM, 'T_MEAN', T_MEAN, 'TARGET_C', TARGET_C, 'TARGET2_C', TARGET2_C, ...
             'DUTY_FULL', DUTY_FULL, 'HEADER', HEADER, 'NCOL', NCOL);
plt = make_plot(cfg);

if nargin > 0
    lines = readlines(replay_file);
    for i = 1:numel(lines)
        plt = handle_line(plt, char(lines(i)));
    end
    plt = update_steps(plt, true);
    res = plt.res;  curva = plt.curva;
    report(plt, cfg);
    return
end

started  = datetime('now');
name     = ['cooler_amp_' char(started, 'yyyy-MM-dd''T''HH-mm-ss')];
here     = fileparts(mfilename('fullpath'));
csv_dir  = fullfile(here, 'csv');  fig_dir = fullfile(here, 'figures');
if ~isfolder(csv_dir), mkdir(csv_dir); end
if ~isfolder(fig_dir), mkdir(fig_dir); end
csv_file = fullfile(csv_dir, [name '.csv']);
fig_file = fullfile(fig_dir, [name '.fig']);

[file, msg] = fopen(csv_file, 'a');
if file < 0
    error('cooler_amp_logger:fopen', 'cannot open %s: %s', csv_file, msg);
end
close_file = onCleanup(@() fclose(file));
port = serialport(PORT, BAUD_RATE);
plt.fig.CloseRequestFcn = @(fig, ~) close_figure(fig, fig_file);
save_fig = onCleanup(@() save_figure(plt.fig, fig_file));

% RTS drives EN, DTR drives GPIO0: a pulse on RTS alone reboots the chip into the firmware
setDTR(port, false);  setRTS(port, true);  pause(0.1);  flush(port, 'input');  setRTS(port, false);
fprintf(file, '# logger: %s, %s at %d baud\n', char(started, 'yyyy-MM-dd HH:mm:ss'), PORT, BAUD_RATE);
fprintf('logging %s into %s; Ctrl+C or closing the figure stops\n', PORT, csv_file);

while isvalid(plt.fig)
    rx = regexprep(char(readline(port)), '[^\x20-\x7E]', '');
    if isempty(rx), continue, end
    if rx(1) ~= '#' && isempty(regexp(rx, '^[\w.,-]+$', 'once'))
        rx = sprintf('# %s', rx);   % boot ROM lines and the like go in as comments
    end
    fprintf(file, '%s\n', rx);
    fprintf('%s\n', rx);
    plt = handle_line(plt, rx);
    if startsWith(rx, '# end of the test')
        plt = update_steps(plt, true);
        report(plt, cfg);
    end
end
res = plt.res;  curva = plt.curva;
end


function plt = make_plot(cfg)
plt.cfg  = cfg;
plt.fig  = figure('Name', 'Cooler amplitude test', 'NumberTitle', 'off');
theme(plt.fig, 'light');
tl = tiledlayout(plt.fig, 3, 1, 'TileSpacing', 'compact');
plt.ax_t = nexttile(tl); hold(plt.ax_t, 'on'); grid(plt.ax_t, 'on'); ylabel(plt.ax_t, '[ºC]');
plt.h_r  = animatedline(plt.ax_t, 'Color', 'k');
plt.h_t  = animatedline(plt.ax_t, 'Color', [0.85 0.1 0.1]);
plt.h_ta = animatedline(plt.ax_t, 'Color', [0.2 0.6 0.2]);
legend(plt.ax_t, 'R (P.O.)', 'T', 'T_a', 'Location', 'northwest');
plt.ax_u = nexttile(tl); hold(plt.ax_u, 'on'); grid(plt.ax_u, 'on'); ylabel(plt.ax_u, 'duty [%]'); xlabel(plt.ax_u, 'tempo [s]');
plt.h_u  = animatedline(plt.ax_u, 'Color', [0 0.35 0.75]);
plt.h_w  = animatedline(plt.ax_u, 'Color', [0.5 0.5 0.5]);
legend(plt.ax_u, 'aquecedor', 'cooler', 'Location', 'northwest');
plt.ax_a = nexttile(tl); hold(plt.ax_a, 'on'); grid(plt.ax_a, 'on');
xlabel(plt.ax_a, 'A do cooler [%]'); ylabel(plt.ax_a, 'oscilação de T [ºC]');
yline(plt.ax_a, cfg.TARGET_C, '--', sprintf('\\pm%g ºC', cfg.TARGET_C), 'HandleVisibility', 'off');
yline(plt.ax_a, cfg.TARGET2_C, ':', sprintf('\\pm%g ºC', cfg.TARGET2_C), 'HandleVisibility', 'off');
plt.h_sw = gobjects(0);   % one line per W0, made as the steps come
plt.data = zeros(0, cfg.NCOL);
plt.res  = table();
plt.curva = table();
plt.last_key = [-1 -1];
end


function plt = handle_line(plt, rx)
if isempty(rx) || ~isvalid(plt.fig) || rx(1) == '#'
    return
end
if any(isletter(rx))   % the column header
    if ~strcmp(rx, plt.cfg.HEADER)
        warning('cooler_amp_logger:header', 'unexpected header: %s', rx);
    end
    return
end
v = sscanf(rx, '%f,')';
if numel(v) ~= plt.cfg.NCOL, return, end
plt.data(end+1, :) = v;
t = v(1);
addpoints(plt.h_r, t, v(7)); addpoints(plt.h_t, t, v(8)); addpoints(plt.h_ta, t, v(9));
addpoints(plt.h_u, t, 100*v(10)/plt.cfg.DUTY_FULL); addpoints(plt.h_w, t, 100*v(11)/plt.cfg.DUTY_FULL);
key = v(3:4);   % block, step: a new segment means the one before is complete
if any(key ~= plt.last_key)
    plt = update_steps(plt, false);
    plt.last_key = key;
end
drawnow limitrate
end


function plt = update_steps(plt, include_last)
% fits every complete step (and the last one, at the end of the test), and averages the end of every complete hold
d = plt.data;
if isempty(d), return, end
cfg = plt.cfg;  w0 = 2*pi/cfg.T_W;
seg = [d(:,3) d(:,4)];
[keys, first] = unique(seg, 'rows', 'stable');
if ~include_last
    keys = keys(1:end-1, :);  first = first(1:end-1);
end

rows = zeros(0, 9);  crows = zeros(0, 3);
for i = 1:size(keys, 1)
    j = seg(:,1) == keys(i,1) & seg(:,2) == keys(i,2);
    t = d(j,1);
    if d(first(i), 2) == 0
        % hold: mean heater duty and T over its last T_MEAN seconds
        jm = t >= t(end) - cfg.T_MEAN;
        dj = d(j, :);
        crows(end+1, :) = [dj(1,5), 100*mean(dj(jm,10))/cfg.DUTY_FULL, mean(dj(jm,8))]; %#ok<AGROW>
        continue
    end
    if t(end) - t(1) < cfg.FIT_PERIODS*cfg.T_W, continue, end   % a step cut short (a replay while the test runs)
    y  = d(j,8);
    jj = t >= t(end) - cfg.FIT_PERIODS*cfg.T_W;   % the last periods, past the transient
    if nnz(jj) < 20, continue, end
    tf = t(jj) - mean(t(jj));
    M  = harm(tf, w0, cfg.N_HARM, true);
    c  = M \ y(jj);
    tg = linspace(0, cfg.T_W, 400)';             % one period of the fitted wave, without the mean and the drift
    wave = harm(tg, w0, cfg.N_HARM, false)*c(3:end);
    rows(end+1, :) = [d(first(i),5), d(first(i),6), (max(wave) - min(wave))/2, hypot(c(3), c(4)), ...
                      hypot(c(5), c(6)), hypot(c(7), c(8)), 60*c(2), c(1), mean(d(j,9))]; %#ok<AGROW>
end
plt.res   = array2table(rows, 'VariableNames', {'W0', 'A', 'swing', 'amp_w0', 'amp_2w0', 'amp_3w0', 'drift_C_min', ...
                                                'T_mean', 'Ta_mean'});
plt.curva = array2table(crows, 'VariableNames', {'W0', 'duty_aquecedor_pct', 'T_mean'});
if isempty(rows), return, end

% one line of swing against A per W0
w0s = unique(plt.res.W0)';
cores = lines(numel(w0s));
delete(plt.h_sw);  plt.h_sw = gobjects(0);
txt = strings(0);
for i = 1:numel(w0s)
    r = plt.res(plt.res.W0 == w0s(i), :);
    plt.h_sw(end+1) = plot(plt.ax_a, r.A, r.swing, 'o-', 'Color', cores(i,:), 'DisplayName', sprintf('W0 = %g %%', w0s(i)));
    [a, x] = cross(r.A, r.swing, cfg.TARGET_C);
    txt(end+1) = sprintf('%g%%: %s', w0s(i), fmt(a, x)); %#ok<AGROW>
end
legend(plt.ax_a, plt.h_sw, 'Location', 'northwest');
title(plt.ax_a, "A para \pm" + cfg.TARGET_C + " ºC (W0: A) -> " + strjoin(txt, '  |  '));
end


function M = harm(t, w0, n, with_line)
% [1 t] (if with_line) and sin, cos of the harmonics 1..n of w0
M = zeros(numel(t), 0);
if with_line, M = [ones(size(t)) t]; end
for h = 1:n, M = [M sin(h*w0*t) cos(h*w0*t)]; end %#ok<AGROW>
end

function [a, extrap] = cross(A, y, target)
% A where y reaches target, by linear interpolation between the steps; past the steps, in proportion to the nearest
% one (extrap = true)
[A, i] = sort(A);  y = y(i);
a = NaN;  extrap = false;
if isempty(y), return, end
k = find(y(1:end-1) < target & y(2:end) >= target, 1);
if ~isempty(k)
    a = A(k) + (target - y(k))*(A(k+1) - A(k))/(y(k+1) - y(k));
elseif y(1) >= target
    a = A(1)*target/y(1);  extrap = true;
elseif y(end) > 0
    a = A(end)*target/y(end);  extrap = true;
end
end

function s = fmt(a, extrap)
if isnan(a), s = 'sem dados'; elseif extrap, s = sprintf('~%.1f %% (extrap.)', a); else, s = sprintf('%.1f %%', a); end
end


function report(plt, cfg)
res = plt.res;
fprintf('\nCooler amplitude test: last %d periods of each step\n', cfg.FIT_PERIODS);
if isempty(res), fprintf('no complete step to analyze\n'); return, end
disp(res)
fprintf('A for +/- %g ºC at each W0 (half the peak to peak | amplitude at w0):\n', cfg.TARGET_C);
for w0 = unique(res.W0)'
    r = res(res.W0 == w0, :);
    [a1, x1] = cross(r.A, r.swing, cfg.TARGET_C);
    [a2, x2] = cross(r.A, r.amp_w0, cfg.TARGET_C);
    fprintf('  W0 = %5.1f %%:  %-22s | %s  ->  faixa %s\n', w0, fmt(a1, x1), fmt(a2, x2), faixa(w0, a1));
end
fprintf('A for +/- %g ºC at each W0 (half the peak to peak):\n', cfg.TARGET2_C);
for w0 = unique(res.W0)'
    r = res(res.W0 == w0, :);
    [a1, x1] = cross(r.A, r.swing, cfg.TARGET2_C);
    fprintf('  W0 = %5.1f %%:  %s  ->  faixa %s\n', w0, fmt(a1, x1), faixa(w0, a1));
end
fprintf('\nStatic cooling curve: mean heater duty that holds the operating point at each W0\n');
disp(plt.curva)
% the heater duty that holds T is in proportion to all the heat lost, so duty(no cooler)/duty(W0) is how much the
% cooler at W0 lowers the static gain of the plant
c = plt.curva;
k0 = find(c.W0 == 0, 1);
if ~isempty(k0)
    fprintf('Static gain of the plant with the cooler against without it (duty at W0 = 0 / duty at W0):\n');
    for k = find(c.W0 > 0)'
        fprintf('  W0 = %5.1f %%:  %.2f   (0.51 at W0 = 50 %% in the position of the tests up to 03/12)\n', ...
                c.W0(k), c.duty_aquecedor_pct(k0)/c.duty_aquecedor_pct(k));
    end
end
end

function s = faixa(w0, a)
% the range of the cooler's duty for +/- 1 ºC, flagged if it does not fit in 0 ~ 100 %
if isnan(a), s = '-'; return, end
s = sprintf('%.1f a %.1f %%', w0 - a, w0 + a);
if w0 - a < 0 || w0 + a > 100, s = [s ' (não cabe em 0-100 %: impossível neste W0)']; end
end


function save_figure(fig, fig_file)
if isvalid(fig)
    set(fig, 'CloseRequestFcn', 'closereq');
    savefig(fig, fig_file);
    fprintf('figure saved in %s\n', fig_file);
end
end

function close_figure(fig, fig_file)
save_figure(fig, fig_file);
delete(fig);
end
