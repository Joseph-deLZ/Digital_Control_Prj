% plot_prj2_response.m
% plots a whole test that prj2_serial_logger.m logged into csv/, from main_prj2.cpp or main_prj2_triang.cpp, in the
% style of the logger's figure:
%   - R, T_C, T_a and the T_C the observer estimated;
%   - the control before the saturation U, the duty applied, the estimated disturbance We and the cooler's duty W,
%     all in % of the PWM;
% marking where each test of the cooler starts. Set CSV_NAME below and run it.
%
% where the logger's figure only makes sense live, this one differs from it:
% - the two tiles share the time axis;
% - the reference step at t = 2800 s and the ISE window, 2100 < t < 3000 s, are only marked if the CSV has that step
%   and goes past 3000 s (main_prj2.cpp). The title then shows the step's Mp, Tp, Tr and ts and the ISE, as the
%   roteiro asks (steps 8 and 12);
% - otherwise, if the cooler ran its triangular wave (main_prj2_triang.cpp), the title shows the amplitudes at w0 of
%   T_a and of T_C - R over its last two periods: how much of the fan reaches the ambient sensor and the
%   temperature. The reading of the last sample, which the logger also shows, is left out

CSV_NAME = 'prj2_response_2026-11-29T10-21-07.csv';   % in csv/, next to this script

DUTY_FULL = 2^16;         % 16 bit PWM: U, duty_cycle, We and w_counts are in counts
T_STEP    = 2800;         % s, the reference step the metrics are measured on
T_ISE     = [2100 3000];  % s, the ISE window
TS_BAND_C = 0.3;          % ºC: ts band, the attenuation the roteiro allows (as prj2_serial_logger.m)
W0        = 2*pi/64;      % rad/s, the frequency of the cooler's triangular wave (T_W = 64 s in the firmware)
N_PERIODS = 2;            % periods of it the amplitudes at w0 are fitted over
TESTS     = {'cooler desligado', 'W constante', 'W triangular'};   % the tests of the cooler, by w_mode: 0, 1 and 2

here = fileparts(mfilename('fullpath'));
data = readtable(fullfile(here, 'csv', CSV_NAME), 'CommentStyle', '#');   % the lines that start with '#' are skipped
t    = data.t_s;
r    = data.R_C;
tc   = data.T_C;
ta   = data.Ta_C;

fig = figure('Name', ['Prj2CDig - espaço de estados + observador de perturbações - ' CSV_NAME], 'NumberTitle', 'off');
theme(fig, "light")
tiles = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact');

ax_t = nexttile(tiles);
hold(ax_t, 'on')
plot(ax_t, t, r,           'Color', 'k', 'LineWidth', 1.2, 'DisplayName', 'R');
plot(ax_t, t, tc,          'Color', 'r', 'LineWidth', 1.2, 'DisplayName', 'T_C');
plot(ax_t, t, data.yhat_C, 'Color', [0.47 0.67 0.19], 'LineStyle', '--', 'DisplayName', 'T_C estimada');
plot(ax_t, t, ta,          'Color', [0 0.45 0.74], 'DisplayName', 'T_a');
grid(ax_t, 'on'), ylabel(ax_t, 'R, T_C, T_a [°C]')
legend(ax_t, 'Location', 'southeast')

ax_u = nexttile(tiles);
hold(ax_u, 'on')
plot(ax_u, t, 100*data.U/DUTY_FULL,          'Color', [0.6 0.6 0.6], 'DisplayName', 'U (sem saturação)');
plot(ax_u, t, 100*data.duty_cycle/DUTY_FULL, 'Color', [0.85 0.33 0.1], 'LineWidth', 1.2, 'DisplayName', 'duty aplicado');
plot(ax_u, t, 100*data.We/DUTY_FULL,         'Color', [0.49 0.18 0.56], 'DisplayName', 'We: perturbação estimada');
plot(ax_u, t, 100*data.w_counts/DUTY_FULL,   'Color', [0.3 0.75 0.93], 'LineStyle', '--', 'LineWidth', 1.2, ...
     'DisplayName', 'W: duty do cooler');
grid(ax_u, 'on'), ylabel(ax_u, 'duty [%]'), xlabel(ax_u, 'Tempo [s]')
ylim(ax_u, [-60 110])   % values beyond are clipped on screen, the CSV keeps them
legend(ax_u, 'Location', 'southeast')

linkaxes([ax_t ax_u], 'x')

% the reference step is the first change of R from one sample before T_STEP on: the firmware samples at Ts, so R
% changes at the first sample after T_STEP. Its metrics need the whole ISE window
k_step = find(t >= T_STEP - 5 & [false; diff(r) ~= 0], 1);
if ~isempty(k_step) && t(end) >= T_ISE(2)
    xline(ax_t, T_STEP, '-.', 'degrau', 'HandleVisibility', 'off');
    xline(ax_t, T_ISE(1), ':', 'janela do ISE', 'HandleVisibility', 'off');
    xline(ax_t, T_ISE(2), ':', 'HandleVisibility', 'off');
    m = step_metrics(t, r, tc, k_step, T_ISE, TS_BAND_C);
    if isinf(m.ts), ts_txt = sprintf('> %.0f s (não acomodou na janela)', m.t_win); else, ts_txt = sprintf('%.1f s', m.ts); end
    title(ax_t, sprintf('Degrau de %.0f s: Mp = %.1f %%  |  Tp = %.1f s  |  Tr = %.1f s  |  ts (±%.1f ºC) = %s  |  ISE (%g-%g s) = %.0f', ...
                        t(k_step), m.Mp, m.Tp, m.Tr, TS_BAND_C, ts_txt, T_ISE, m.ISE))
elseif any(data.w_mode == 2)
    % the last N_PERIODS periods of the triangular wave
    t_end = t(find(data.w_mode == 2, 1, 'last'));
    j     = data.w_mode == 2 & t >= t_end - N_PERIODS*2*pi/W0;
    [a_ta, a_e] = amplitude_w0(t(j), ta(j), tc(j) - r(j), W0);
    title(ax_t, sprintf('amplitude em w0 nos últimos %d períodos do cooler:  T_a = %.2f °C  |  T_C - R = %.2f °C', ...
                        N_PERIODS, a_ta, a_e))
end

% where each test of the cooler starts: the first sample of each w_mode
for k = find([true; diff(data.w_mode) ~= 0])'
    xline(ax_t, t(k), ':', TESTS{data.w_mode(k) + 1}, 'LabelOrientation', 'horizontal', ...
          'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
    xline(ax_u, t(k), ':', 'HandleVisibility', 'off');
end


function m = step_metrics(t, r, tc, k0, t_ise, ts_band)
% Mp, Tp, Tr (10-90 %) and ts of the reference step at sample k0, measured until the end of the ISE window, and the
% ISE (trapezoidal) over the window, as prj2_serial_logger.m computes them. ts: last entry of T into R +/- ts_band
% (ºC); Inf if T is outside it at the window's end (ts longer than the window, m.t_win)
y0 = r(k0 - 1);  y1 = r(k0);
j  = t >= t(k0) & t < t_ise(2);
tj = t(j) - t(k0);  s = (tc(j) - y0)/(y1 - y0);   % the response normalized by the step

[s_max, k_max] = max(s);
m.Mp = (s_max - 1)*100;
m.Tp = tj(k_max);
m.Tr = tj(find(s >= 0.9, 1)) - tj(find(s >= 0.1, 1));
if isempty(m.Tr), m.Tr = NaN; end
m.t_win = t_ise(2) - t(k0);
outside = abs(tc(j) - y1) > ts_band;
if outside(end), m.ts = Inf; elseif any(outside), m.ts = tj(find(outside, 1, 'last') + 1); else, m.ts = 0; end

j = t >= t_ise(1) & t <= t_ise(2);
m.ISE = trapz(t(j), (r(j) - tc(j)).^2);
end


function [a_ta, a_e] = amplitude_w0(t, ta, e, w0)
% amplitudes of the components at w0 of T_a and of e = T_C - R, by least squares on a sine and a cosine at w0 plus a
% constant, as prj2_serial_logger.m fits them: the read noise, much larger sample to sample, averages out. NaN with
% fewer than 10 samples
if numel(t) < 10
    a_ta = NaN;  a_e = NaN;
    return
end
c    = [ones(size(t)) sin(w0*t) cos(w0*t)] \ [ta, e];
a_ta = hypot(c(2,1), c(3,1));
a_e  = hypot(c(2,2), c(3,2));
end
