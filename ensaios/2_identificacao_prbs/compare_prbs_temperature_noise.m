% compare_prbs_temperature_noise.m
% compares how noisy the temperatures of the three open loop PRBS tests in ensaios/2_identificacao_prbs/csv are: the
% ambient one (Ta), the load one (T) and T - Ta, the output the identification uses. Each test is cut to the
% window the identification uses, the 31500 s of the PRBS. In the 16/10 test the PRBS never started (the duty
% stayed at its preheat level all along), so its window starts where the preheat of main_prbs.cpp ends instead.
%
% the noise of a signal x is measured by its standard deviation, estimated from the differences between
% consecutive samples: sigma = std(diff(x)) / sqrt(2). Within one sample (Ts = 1 s) the temperature itself
% barely changes, so diff(x) is almost only the difference of two noise samples, whose variance is twice that
% of the noise when the noise is white (uncorrelated from one sample to the next). Unlike the residual of a
% smoothing filter, it has no window to choose and does not depend on how well that filter follows the
% response to the PRBS.
%
% - figure 1: the three signals of each test, on the same scale along each row
% - figure 2: the distribution of diff(x) of each signal, whose width grows with the noise, and its Allan
%   deviation, the noise left after averaging over tau seconds
% - command window: sigma of each signal, the correlation between the noises of T and Ta, and the SNR of
%   T - Ta in the tests with PRBS

WINDOW_S  = 31500;  % length of the window: the whole PRBS, N = 31500 samples of Ts = 1 s (create_prbs_header.m)
PREHEAT_S = 600;    % start of the window in a test without PRBS: PRBS_START_TIME_S of main_prbs.cpp
BLOCK_S   = 1500;   % length of the blocks sigma is also estimated on, to show how much it varies along a test
TAUS_S    = unique(round(logspace(0, log10(WINDOW_S / 4), 40)));  % averaging times of the Allan deviation

here    = fileparts(mfilename('fullpath'));
csv_dir = fullfile(here, '..', 'ensaios', '2_identificacao_prbs', 'csv');

% one test per column of figure 1 and per color of figure 2; the ADC attenuation in the name is that of the
% firmware that logged the test
tests = struct( ...
    'file', {'prbs_response_2026-10-12T17-52-33.csv', ...
             'prbs_response_2026-10-16T22-40-18.csv', ...
             'prbs_response_2026-10-17T20-14-43.csv'}, ...
    'name', {'12/10 (ADC 2.5 dB)', '16/10 (ADC 0 dB)', '17/10 (ADC 0 dB)'});

SIGNAL_VARS   = {'Ta_C', 'T_C', 'dT_C'};             % the rows of figure 1 and the columns of figure 2
SIGNAL_LABELS = {'T_{amb}', 'T (carga)', 'T - T_{amb}'};

COLORS = hex2rgb(["#2a78d6"; "#eb6834"; "#1baf7a"]);  % one per test: blue, orange, aqua
GUIDE_COLOR = hex2rgb("#898781");                     % the white noise guide of the Allan deviation

n_tests   = numel(tests);
n_signals = numel(SIGNAL_VARS);
noise_std  = zeros(n_tests, n_signals);  % sigma of each test (row) and signal (column), in degC
noise_corr = zeros(n_tests, 1);          % correlation between the noises of T and Ta
snr_db     = nan(n_tests, 1);            % SNR of T - Ta, only in the tests with PRBS
for k = 1:n_tests
    prbs_table = read_prbs_csv(fullfile(csv_dir, tests(k).file));

    first = find(prbs_table.prbs_state ~= "--", 1);  % first sample whose duty the PRBS set
    tests(k).has_prbs = ~isempty(first);
    if ~tests(k).has_prbs
        first = find(prbs_table.t_s > PREHEAT_S, 1);
    end
    window = first : first + WINDOW_S - 1;
    assert(window(end) <= height(prbs_table), '%s ends before the %d s window does', tests(k).file, WINDOW_S);

    tests(k).t_h = prbs_table.t_s(window) / 3600;
    tests(k).x   = prbs_table{window, SIGNAL_VARS};  % one column per signal

    jumps = diff(tests(k).x);  % differences between consecutive samples
    noise_std(k, :) = std(jumps) / sqrt(2);

    % the same estimate on each block of BLOCK_S samples: blocks along the 2nd dimension, signals along the 3rd
    blocks = reshape(tests(k).x(1 : BLOCK_S * floor(WINDOW_S / BLOCK_S), :), BLOCK_S, [], n_signals);
    tests(k).block_std = squeeze(std(diff(blocks), 0, 1)) / sqrt(2);  % one row per block

    % near 0, the noises are independent and their variances add up in T - Ta
    r = corrcoef(jumps(:, 1), jumps(:, 2));
    noise_corr(k) = r(1, 2);

    % the power of the signal is the variance of T - Ta minus that of the noise, independent of it. Without
    % PRBS, T - Ta only drifts with Ta, so there is no response to compare the noise with
    if tests(k).has_prbs
        snr_db(k) = 10 * log10((var(tests(k).x(:, 3)) - noise_std(k, 3)^2) / noise_std(k, 3)^2);
    end

    tests(k).adev = allan_deviation(tests(k).x, TAUS_S);  % one column per signal
end

fprintf('sigma = std(diff(x)) / sqrt(2) over the %d s window, in degC; in brackets, its min and max over the %d s blocks\n', ...
        WINDOW_S, BLOCK_S);
fprintf('%-20s%-22s%-22s%-22s%-24s%-12s%s\n', 'test', 'Ta', 'T', 'T - Ta', 'sqrt(sT^2 + sTa^2)', 'corr(T,Ta)', 'SNR(T - Ta)');
for k = 1:n_tests
    [block_min, block_max] = bounds(tests(k).block_std);
    fprintf('%-20s', tests(k).name);
    fprintf('%.3f [%.3f %.3f]   ', [noise_std(k, :); block_min; block_max]);
    fprintf('%-24.3f%-12.3f', hypot(noise_std(k, 1), noise_std(k, 2)), noise_corr(k));
    if tests(k).has_prbs
        fprintf('%.1f dB\n', snr_db(k));
    else
        fprintf('- (no PRBS)\n');
    end
end


%% figure 1: the signals
% undocked, so that the size holds: the same 1540 x 796 px of the figures in prbs-figures
fig_signals = figure('WindowStyle', 'normal', 'Position', [1 1 1540 796]);
theme(fig_signals, "light")
tl = tiledlayout(fig_signals, n_signals, n_tests, 'TileSpacing', 'compact');
title(tl, sprintf('Temperaturas dos ensaios PRBS em malha aberta, na janela da identificação (%.2f h)', ...
                  WINDOW_S / 3600));

ax = gobjects(n_signals, n_tests);
for s = 1:n_signals
    for k = 1:n_tests
        ax(s, k) = nexttile(tl);
        plot(ax(s, k), tests(k).t_h, tests(k).x(:, s), 'Color', COLORS(k, :), 'LineWidth', 0.5);
        text(ax(s, k), 0.015, 0.96, sprintf('\\sigma_{ruído} = %.2f °C', noise_std(k, s)), 'Units', 'normalized', ...
             'VerticalAlignment', 'top', 'BackgroundColor', 'w', 'Margin', 1);
        grid(ax(s, k), 'on');
    end

    % the same scale along the row, so that the thickness of the bands compares from one test to the other. The
    % room at the top is for the sigma label, which would otherwise hide the top of a band
    [row_min, row_max] = bounds(cell2mat(arrayfun(@(test) test.x(:, s), tests, 'UniformOutput', false)), 'all');
    set(ax(s, :), 'YLim', [row_min row_max] + [-0.05 0.25] * (row_max - row_min));
    ylabel(ax(s, 1), [SIGNAL_LABELS{s} ' [°C]']);
    set(ax(s, 2:end), 'YTickLabel', {});
end

for k = 1:n_tests
    if tests(k).has_prbs
        title(ax(1, k), {tests(k).name, 'PRBS'});
    else
        title(ax(1, k), {tests(k).name, 'duty constante (a PRBS não iniciou)'});
    end
    xlabel(ax(end, k), 'tempo [h]');
end
set(ax(1:end - 1, :), 'XTickLabel', {});
linkaxes(ax(:), 'x');
xlim(ax(1), [0 ceil(max(arrayfun(@(test) test.t_h(end), tests)))]);


%% figure 2: the noise indicators
fig_noise = figure('WindowStyle', 'normal', 'Position', [1 1 1540 796]);
theme(fig_noise, "light")
tl = tiledlayout(fig_noise, 2, n_signals, 'TileSpacing', 'compact');
title(tl, 'Indicadores do ruído, na janela da identificação: \sigma_{ruído} = std(x[k] - x[k-1]) / \surd2');

% one bin per possible difference: the CSVs carry steps of 0.1 degC, the 1 mV of the LM35
EDGES = -5.05 : 0.1 : 5.05;

ax_hist = gobjects(1, n_signals);
ax_adev = gobjects(1, n_signals);
for s = 1:n_signals
    ax_hist(s) = nexttile(tl, s);
    hold(ax_hist(s), 'on');
    for k = 1:n_tests
        histogram(ax_hist(s), diff(tests(k).x(:, s)), EDGES, 'Normalization', 'probability', ...
                  'DisplayStyle', 'stairs', 'EdgeColor', COLORS(k, :), 'LineWidth', 1.5, ...
                  'DisplayName', sprintf('%s: \\sigma_{ruído} = %.2f °C', extractBefore(tests(k).name, ' '), ...
                                         noise_std(k, s)));
    end
    title(ax_hist(s), SIGNAL_LABELS{s});
    xlabel(ax_hist(s), 'x[k] - x[k-1] [°C]');
    legend(ax_hist(s), 'Location', 'northeast');

    ax_adev(s) = nexttile(tl, n_signals + s);
    hold(ax_adev(s), 'on');
    for k = 1:n_tests
        plot(ax_adev(s), TAUS_S, tests(k).adev(:, s), 'Color', COLORS(k, :), 'LineWidth', 1.5, ...
             'DisplayName', tests(k).name);
    end
    % averaging tau samples of white noise divides its sigma by sqrt(tau): the slope the curves follow while
    % the noise dominates. Drawn from the largest sigma, above every curve
    plot(ax_adev(s), TAUS_S, max(noise_std(:, s)) ./ sqrt(TAUS_S), ':', 'Color', GUIDE_COLOR, 'LineWidth', 1.5, ...
         'DisplayName', 'ruído branco (cai com 1 / \surd\tau)');
    set(ax_adev(s), 'XScale', 'log', 'YScale', 'log');
    xlabel(ax_adev(s), 'tempo de média \tau [s]');
end
ylabel(ax_hist(1), 'fração das amostras');
ylabel(ax_adev(1), 'desvio de Allan [°C]');

% the same scales along each row, so that the signals also compare with each other. The room above the
% tallest histogram keeps its peak below the legend
highest_bin = max(arrayfun(@(h) max(h.Values), findobj(ax_hist, 'Type', 'histogram')));
set(ax_hist, 'XLim', [-3 3], 'YLim', [0 1.35 * highest_bin]);
set(ax_adev, 'XLim', TAUS_S([1 end]), ...
             'YLim', [min(arrayfun(@(a) a.YLim(1), ax_adev)) max(arrayfun(@(a) a.YLim(2), ax_adev))]);
for a = [ax_hist ax_adev]
    grid(a, 'on');
end
set(ax_adev, 'XMinorGrid', 'off', 'YMinorGrid', 'off');  % a line per decade is enough
lgd = legend(ax_adev(1), 'Orientation', 'horizontal');
lgd.Layout.Tile = 'south';


function prbs_table = read_prbs_csv(csv_path)
% reads a prbs_response_*.csv into a table, one variable per column of its header. Unlike readtable with
% 'CommentStyle', it also reads the 16/10 capture, logged entirely as comments: that firmware printed ', '
% between the fields, and prbs_serial_logger.m comments out every line with a character other than letters,
% digits and _ . , -
text_lines = readlines(csv_path);
text_lines = erase(regexprep(text_lines, '^#', ''), ' ');  % uncommented, without the spaces of the 16/10 firmware

names = split(text_lines(find(startsWith(text_lines, 't_s,'), 1)), ',')';

% data rows start with the time stamp and have one field per column: that leaves out the lines of the boot ROM
% and the messages of the firmware ('# I ...', '# W ...')
is_row = startsWith(text_lines, digitsPattern + "." + digitsPattern + ",") ...
         & count(text_lines, ',') == numel(names) - 1;
fields = split(text_lines(is_row), ',');  % one row per line, one column per field

prbs_table = table();
for k = 1:numel(names)
    if ismember(names(k), ["prbs_state" "duty_bin"])  % text: '--', 'PRBS_LOW', 'PRBS_HIGH'; the duty in binary
        prbs_table.(names(k)) = fields(:, k);
    else
        prbs_table.(names(k)) = str2double(fields(:, k));
    end
end
end


function adev = allan_deviation(x, taus)
% overlapping Allan deviation of each column of x, sampled every second, at the averaging times taus (in
% samples): the means of every run of tau consecutive samples, then the root of half the mean square of the
% difference between each mean and that of the next run, tau samples ahead (NIST SP 1065, sec. 5.2.4, eq. 10;
% the cumulative sum is the "integrate first" of its eq. 11). For white noise it is sigma / sqrt(tau), so at
% tau = 1 it is the sigma of std(diff(x)) / sqrt(2)
sums = [zeros(1, size(x, 2)); cumsum(x)];
adev = nan(numel(taus), size(x, 2));
for k = 1:numel(taus)
    m = taus(k);
    run_means = (sums(1 + m:end, :) - sums(1:end - m, :)) / m;
    jumps     = run_means(1 + m:end, :) - run_means(1:end - m, :);
    adev(k, :) = sqrt(mean(jumps .^ 2) / 2);
end
end
