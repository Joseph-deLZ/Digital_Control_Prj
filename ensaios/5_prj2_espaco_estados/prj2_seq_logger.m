function resumo = prj2_seq_logger(raw_file, show)
% prj2_seq_logger.m
% logger of main_prj2_seq.cpp (PlatformIO env prj2_seq): the Prj2CDig controller on its one hour time line, once
% per range of the cooler, back to back, to leave running unattended. It writes, in a new folder csv/seq_<start>/:
%   - seq_<start>_raw.txt   every line the ESP32 sent, as it arrives (the whole run, to replay it later);
%   - one CSV per test, prj2_seq_<start>_<n>_W<W0>A<A>.csv, in the format of prj2_serial_logger.m, so
%     plot_prj2_response.m and prj2_serial_logger(csv_file) also read it;
%   - one figure per test (.fig and .png), saved when the test ends;
%   - resumo.csv, one row per finished test, rewritten at the end of each test.
% At the end of each test it prints its metrics, as prj2_serial_logger.m measures them: Mp, Tr and ts of the
% reference step at t = 2800 s (ts: the last entry into R +/- 0.5 ºC, 5 % of the step, up to 3000 s), the ISE over 2100-3000 s, plus
%   - faixa_100s_C: the band T stays in from 100 s after the step to 3000 s, the one ts < 100 s would need;
%   - res_w0_C: amplitude at w0 of T - R over 2550-2800 s (triangle on, R constant), the attenuation spec;
%   - irreg_C: std of T - R over the same window once w0, 2w0, 3w0 and a line are taken out: the part of the
%     disturbance the observer does not model, as the slow drifts of the fan near its stall.
%
%   prj2_seq_logger              logs the board, live; Ctrl+C or closing the figure stops it
%   prj2_seq_logger(raw_file)    replays a seq_<start>_raw.txt: rewrites its CSVs, figures and resumo.csv
%   prj2_seq_logger(raw_file, true)   the same, through the live plot (to check it)
%
% Starting the logger reboots the board, so the sequence starts over. Only one program at a time can hold the port:
% close the PlatformIO monitor first.

PORT      = 'COM3';
BAUD_RATE = 115200;
DUTY_FULL = 2^16;
T_STEP    = 2800;         % s, the reference step the metrics are measured on
T_ISE     = [2100 3000];  % s, the ISE window, which also ends the ts window
TS_BAND_C = 0.05*10;      % ºC, the band of ts: 5 % of the 10 ºC step (see prj2_serial_logger.m)
T_RES     = [2550 2800];  % s, the residual at w0: triangle on and R constant
W0        = 2*pi/64;      % rad/s

live = nargin == 0;
plot_on = live || (nargin > 1 && show);
if live
    started = datetime('now');
    stamp   = char(started, 'yyyy-MM-dd''T''HH-mm-ss');
    here    = fileparts(mfilename('fullpath'));
    out_dir = fullfile(here, 'csv', ['seq_' stamp]);
    mkdir(out_dir);
    raw_path = fullfile(out_dir, ['seq_' stamp '_raw.txt']);
else
    [out_dir, raw_name] = fileparts(raw_file);
    stamp    = regexprep(raw_name, '^seq_|_raw$', '');
    raw_path = raw_file;
end

% the state the nested functions share
fid      = -1;          % CSV of the test that runs
n_test   = 0;           % tests seen, in the order they came (a reboot of the board starts its count over)
cur      = struct('k', NaN, 'n', NaN, 'w0', NaN, 'a', NaN, 'name', '');
data     = zeros(0, 14);
preamble = strings(0);  % the lines before the first test
resumo   = table();
done     = false;

fig = [];
if plot_on
    fig = figure('Name', 'Prj2CDig - sequência de ensaios', 'NumberTitle', 'off');
    theme(fig, 'light')
    tl   = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact');
    ax_t = nexttile(tl);
    h_r  = animatedline(ax_t, 'Color', 'k', 'LineWidth', 1.2, 'DisplayName', 'R');
    h_y  = animatedline(ax_t, 'Color', 'r', 'LineWidth', 1.2, 'DisplayName', 'T');
    h_ta = animatedline(ax_t, 'Color', [0 0.45 0.74], 'DisplayName', 'Ta');
    grid(ax_t, 'on'), ylabel(ax_t, 'R, T, Ta [ºC]'), legend(ax_t, 'Location', 'southeast')
    ax_u = nexttile(tl);
    h_us = animatedline(ax_u, 'Color', [0.85 0.33 0.1], 'LineWidth', 1.2, 'DisplayName', 'duty aplicado');
    h_w  = animatedline(ax_u, 'Color', [0.3 0.75 0.93], 'LineWidth', 1.2, 'DisplayName', 'cooler W');
    grid(ax_u, 'on'), ylabel(ax_u, '[%]'), xlabel(ax_u, 't [s]'), ylim(ax_u, [-5 105])
    legend(ax_u, 'Location', 'southeast')   % no linkaxes: on empty axes it fixes x at 0 ~ 1 s
end

if ~live
    rx_lines = readlines(raw_path);
    for i = 1:numel(rx_lines)
        handle_line(char(rx_lines(i)));
    end
    finish_test('incompleto');   % a run cut short leaves its last test open
    return
end

[raw, msg] = fopen(raw_path, 'a');
if raw < 0
    error('prj2_seq_logger:fopen', 'cannot open %s: %s', raw_path, msg);
end
cleanup = onCleanup(@() on_exit());
port = serialport(PORT, BAUD_RATE);
port.Timeout = 30;
fig.CloseRequestFcn = @(f, ~) delete(f);

% RTS drives EN, DTR drives GPIO0: a pulse on RTS alone reboots the chip into the firmware
setDTR(port, false);  setRTS(port, true);  pause(0.1);  flush(port, 'input');  setRTS(port, false);
fprintf(raw, '# logger: %s, %s at %d baud\n', char(started, 'yyyy-MM-dd HH:mm:ss'), PORT, BAUD_RATE);
fprintf('logging %s into %s; Ctrl+C or closing the figure stops\n', PORT, out_dir);

while ~done && isvalid(fig)
    rx = regexprep(char(readline(port)), '[^\x20-\x7E]', '');
    if isempty(rx), continue, end
    if rx(1) ~= '#' && isempty(regexp(rx, '^[\w.,-]+$', 'once'))
        rx = sprintf('# %s', rx);   % boot ROM lines and the like go in as comments
    end
    fprintf(raw, '%s\n', rx);
    handle_line(rx);
end


    function handle_line(rx)
        if isempty(rx), return, end
        tk = regexp(rx, '^# test (\d+) of (\d+) at [\d.]+ s since the boot: cooler ([\d.]+) \+/- ([\d.]+)', ...
                    'tokens', 'once');
        if ~isempty(tk)
            finish_test('incompleto');   % a test still open here was cut short (a reboot)
            start_test(str2double(tk));
        end
        if fid >= 0
            fprintf(fid, '%s\n', rx);
        else
            preamble(end + 1) = string(rx);
        end
        if rx(1) == '#'
            if live && ~startsWith(rx, '# test'), fprintf('%s\n', rx); end
            if startsWith(rx, '# end of test')
                finish_test('completo');
            elseif startsWith(rx, '# SAFETY STOP')
                finish_test('parada de segurança');
                done = true;
            elseif startsWith(rx, '# end of the sequence')
                done = true;
            end
            return
        end
        v = sscanf(rx, '%f,');
        if fid < 0 || numel(v) ~= 14, return, end
        data(end + 1, :) = v.';
        if plot_on
            addpoints(h_r, v(1), v(2));  addpoints(h_y, v(1), v(3));  addpoints(h_ta, v(1), v(4));
            addpoints(h_us, v(1), 100*v(8)/DUTY_FULL);  addpoints(h_w, v(1), 100*v(13)/DUTY_FULL);
            if mod(size(data, 1), 20) == 1
                fprintf('ensaio %d de %d (cooler %g +/- %g %%): t = %.0f s, R = %.1f, T = %.2f ºC\n', ...
                        cur.k, cur.n, cur.w0, cur.a, v(1), v(2), v(3));
            end
            drawnow limitrate
        end
    end


    function start_test(tk)
        n_test = n_test + 1;
        cur = struct('k', tk(1), 'n', tk(2), 'w0', tk(3), 'a', tk(4), ...
                     'name', sprintf('prj2_seq_%s_%d_W%gA%g', stamp, n_test, tk(3), tk(4)));
        [fid, msg2] = fopen(fullfile(out_dir, [cur.name '.csv']), 'w');
        if fid < 0
            error('prj2_seq_logger:fopen', 'cannot open %s: %s', cur.name, msg2);
        end
        fprintf(fid, '%s\n', preamble);   % the logger's and the boot's lines, in every CSV
        data = zeros(0, 14);
        if plot_on
            clearpoints(h_r);  clearpoints(h_y);  clearpoints(h_ta);  clearpoints(h_us);  clearpoints(h_w);
            title(ax_t, sprintf('ensaio %d de %d: cooler %g \\pm %g %%', cur.k, cur.n, cur.w0, cur.a))
            fprintf('\n===== ensaio %d de %d: cooler %g +/- %g %% =====\n', cur.k, cur.n, cur.w0, cur.a);
        end
    end


    function finish_test(status)
        if fid < 0, return, end
        fclose(fid);  fid = -1;
        m = metrics(data);
        row = table(n_test, cur.k, cur.w0, cur.a, string(status), m.t_end, m.Mp, m.Tr, m.ts, m.faixa_100s_C, ...
                    m.ISE, m.res_w0_C, m.irreg_C, m.erro_3000_C, ...
                    'VariableNames', {'n', 'ensaio', 'W0', 'A', 'status', 't_final_s', 'Mp', 'Tr', 'ts', ...
                                      'faixa_100s_C', 'ISE', 'res_w0_C', 'irreg_C', 'erro_3000_C'});
        resumo = [resumo; row];
        writetable(resumo, fullfile(out_dir, 'resumo.csv'));
        fprintf(['\n>> ensaio %d (cooler %g +/- %g %%, %s): Mp = %.1f %% | Tr = %.1f s | ts (±%.1f ºC) = %s | ' ...
                 'faixa p/ ts = 100 s: ±%.2f ºC | ISE = %.0f | resíduo w0 = %.3f ºC | irregular = %.3f ºC\n\n'], ...
                cur.k, cur.w0, cur.a, status, m.Mp, m.Tr, TS_BAND_C, fmt_ts(m.ts), m.faixa_100s_C, m.ISE, ...
                m.res_w0_C, m.irreg_C);
        save_test_figure(m);
    end


    function m = metrics(d)
        m = struct('t_end', NaN, 'Mp', NaN, 'Tr', NaN, 'ts', NaN, 'faixa_100s_C', NaN, 'ISE', NaN, ...
                   'res_w0_C', NaN, 'irreg_C', NaN, 'erro_3000_C', NaN);
        if isempty(d), return, end
        t = d(:,1);  r = d(:,2);  y = d(:,3);
        m.t_end = t(end);
        j = t >= T_RES(1) & t < T_RES(2);
        if nnz(j) > 50
            tj = t(j);  e = y(j) - r(j);
            M = [ones(size(tj)) tj - mean(tj)];
            for h = 1:3, M = [M sin(h*W0*tj) cos(h*W0*tj)]; end %#ok<AGROW>
            c = M \ e;
            m.res_w0_C = hypot(c(3), c(4));
            m.irreg_C  = std(e - M*c);
        end
        k0 = find(t >= T_STEP - 5 & [false; diff(r) ~= 0], 1);
        if isempty(k0) || t(end) < T_ISE(2), return, end
        y0 = r(k0 - 1);  y1 = r(k0);
        j  = t >= t(k0) & t < T_ISE(2);
        tj = t(j) - t(k0);  s = (y(j) - y0)/(y1 - y0);  e = y(j) - y1;
        m.Mp = (max(s) - 1)*100;
        tr = tj(find(s >= 0.9, 1)) - tj(find(s >= 0.1, 1));
        if ~isempty(tr), m.Tr = tr; end
        out = abs(e) > TS_BAND_C;
        if out(end), m.ts = Inf; elseif any(out), m.ts = tj(find(out, 1, 'last') + 1); else, m.ts = 0; end
        m.faixa_100s_C = max(abs(e(tj >= 100)));
        m.erro_3000_C  = mean(e(tj >= tj(end) - 20));
        j = t >= T_ISE(1) & t <= T_ISE(2);
        m.ISE = trapz(t(j), (r(j) - y(j)).^2);
    end


    function save_test_figure(m)
        if isempty(data), return, end
        f = figure('Visible', 'off', 'Position', [50 50 1200 700]);
        theme(f, 'light')
        tl2 = tiledlayout(f, 2, 1, 'TileSpacing', 'compact');
        a1 = nexttile(tl2);
        plot(a1, data(:,1), data(:,2), 'k', data(:,1), data(:,3), 'r', data(:,1), data(:,4), 'LineWidth', 1.1)
        grid(a1, 'on'), ylabel(a1, 'R, T, Ta [ºC]'), legend(a1, 'R', 'T', 'Ta', 'Location', 'southeast')
        xline(a1, T_STEP, '-.', 'HandleVisibility', 'off'), xline(a1, T_ISE, ':', 'HandleVisibility', 'off')
        title(a1, {sprintf('ensaio %d de %d: cooler %g \\pm %g %%', cur.k, cur.n, cur.w0, cur.a), ...
                   sprintf('Mp = %.1f %%  |  Tr = %.1f s  |  ts (\\pm%.1f ºC) = %s  |  ISE = %.0f  |  resíduo w0 = %.3f ºC', ...
                           m.Mp, m.Tr, TS_BAND_C, fmt_ts(m.ts), m.ISE, m.res_w0_C)})
        a2 = nexttile(tl2);
        plot(a2, data(:,1), 100*data(:,8)/DUTY_FULL, data(:,1), 100*data(:,13)/DUTY_FULL, 'LineWidth', 1.1)
        grid(a2, 'on'), ylabel(a2, '[%]'), xlabel(a2, 't [s]'), ylim(a2, [-5 105])
        legend(a2, 'duty aplicado', 'cooler W', 'Location', 'southeast'), linkaxes([a1 a2], 'x')
        savefig(f, fullfile(out_dir, [cur.name '.fig']));
        exportgraphics(f, fullfile(out_dir, [cur.name '.png']), 'Resolution', 110);
        close(f)
    end


    function on_exit()
        finish_test('incompleto');
        if raw >= 0, fclose(raw); end
        fprintf('arquivos em %s\n', out_dir);
    end


    function s = fmt_ts(ts)
        if isnan(ts), s = 'sem dados'; elseif isinf(ts), s = '> janela'; else, s = sprintf('%.1f s', ts); end
    end
end
