% figuras_relatorio
%
% Figuras do relatório Prj1 + Prj2 (docs/relatorio/build/figuras/), no
% tamanho de coluna do template IFAC (8,4 cm) ou de página (17,6 cm):
%   prbs_0211.pdf      resposta ao PRBS da identificação de 02/11
%   compare_0211.pdf ajuste do modelo P2DZ na validação
%   sim_obsw.pdf               Simulink: com e sem o observador ObsW
%   ensaio_0312.pdf            ensaio final de 1 h na ESP32 (03/12)
%   degrau_2800.pdf            degrau de 2800 s: ensaio x simulação
%
% Usa o projeto de Prj2CDig_p1_projeto.m (roda-o se K e L não estiverem no
% workspace) e o modelo Prj2CDig_zoh.slx de Prj2CDig_p2_simulink.m, sem
% regravar os resultados deste.

aqui = fileparts(mfilename('fullpath'));
raiz = fileparts(fileparts(aqui));
saida = fullfile(raiz, 'docs', 'relatorio', 'build', 'figuras');
if ~exist('K', 'var') || ~exist('L', 'var')
    run(fullfile(aqui, 'Prj2CDig_p1_projeto.m'));
    aqui = fileparts(mfilename('fullpath')); raiz = fileparts(fileparts(aqui));
    saida = fullfile(raiz, 'docs', 'relatorio', 'build', 'figuras');
end
COL = 8.4; PAG = 17.6;   % cm
cores = struct('r', [0 0 0], 'y', [0.85 0.1 0.1], 'b', [0 0.35 0.75], 'g', [0.2 0.6 0.2], 'c', [0.5 0.5 0.5]);

%%%%%%%%%%%%%%%%%%%%
% 1) Identificação de 02/11
csv = fullfile(raiz, 'src', 'open_loop_test-prbs', 'csv', 'prbs_response_2026-11-02T19-12-58.csv');
opts = detectImportOptions(csv, 'CommentStyle', '#', 'Delimiter', ',');
opts = setvartype(opts, {'prbs_state'}, 'string');
P = readtable(csv, opts);
k1 = find(P.prbs_state == "PRBS_HIGH", 1); k2 = find(P.prbs_state ~= "--", 1, 'last');
t = P.t_s(k1:k2); y = P.dT_C(k1:k2); u = P.duty_counts(k1:k2);
fprintf('PRBS: %.2f h, níveis %d e %d contagens (%.1f e %.1f %%), T - Ta de %.1f a %.1f ºC\n', ...
    (t(end) - t(1))/3600, min(u), max(u), 100*min(u)/65535, 100*max(u)/65535, min(y), max(y));
fig = novo(COL, 6.2);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'tight', 'Padding', 'compact');
ax = nexttile(tl); plot(ax, (t - t(1))/3600, y, 'Color', cores.b); grid(ax, 'on'); ylabel(ax, 'T - T_a [ºC]'); xticklabels(ax, {});
ax = nexttile(tl); plot(ax, (t - t(1))/3600, 100*u/65535, 'Color', cores.y); grid(ax, 'on'); ylabel(ax, 'duty [%]'); xlabel(ax, 'tempo [h]');
ylim(ax, [100*min(u)/65535 - 2, 100*max(u)/65535 + 2]);
salva(fig, fullfile(saida, 'prbs_0211.pdf'));

% validação: os últimos 23 % do PRBS (a partição escolhida em system_identification_2026-11-02T19-12-58.m)
nv = round(0.77*numel(t)); jv = nv+1:numel(t);
Gp = idproc('P2DZ', 'Kp', Kp, 'Tp1', Tp1, 'Tp2', Tp2, 'Tz', Tz, 'Td', Td);
dv = iddata(y(jv) - mean(y(jv)), u(jv) - mean(u(jv)), 1);
[ym, fit] = compare(dv, Gp);
fprintf('ajuste na validação (NRMSE): %.1f %%\n', fit);
tv = (0:numel(jv)-1)'/3600;
fig = novo(COL, 4.2); ax = axes(fig);
plot(ax, tv, dv.y, 'Color', cores.c); hold(ax, 'on'); plot(ax, tv, ym.y, 'Color', cores.b, 'LineWidth', 1);
grid(ax, 'on'); xlabel(ax, 'tempo [h]'); ylabel(ax, '\Delta(T - T_a) [ºC]'); xlim(ax, [0 tv(end)]);
legend(ax, 'medido', sprintf('modelo (%.1f %%)', fit), 'Location', 'southoutside', 'Orientation', 'horizontal', 'Box', 'off');
salva(fig, fullfile(saida, 'compare_0211.pdf'));

%%%%%%%%%%%%%%%%%%%%
% 2) Simulink: com e sem ObsW (com Anti-WindUp), as condições de Prj2CDig_p2_simulink.m
Ta = 28; PO = 60; Sat = 2^16 - 1; AmpW0 = 0.02*0.981/0.654;
x1i = Ta*Tp1; x2i = Ta*Tp2; xii = AmpW0; %#ok<NASGU>
mdl = 'Prj2CDig_zoh'; addpath(aqui); load_system(mdl);
sim_res = struct();
for k = 1:2
    in = Simulink.SimulationInput(mdl);
    in = in.setBlockParameter([mdl '/Anti-WindUp'], 'sw', '0');
    in = in.setBlockParameter([mdl '/ObsW'], 'sw', num2str(k - 1));   % '0' = com ObsW
    in = in.setModelParameter('StopTime', '3600', 'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');
    in = in.setPreSimFcn(@(x) registra(mdl));
    out = sim(in);
    for nm = ["R" "Y" "Us" "We"]
        s = out.logsout.get(char(nm)).Values; sim_res(k).(char(nm)) = s.Data(:); sim_res(k).(['t' char(nm)]) = s.Time(:);
    end
end
close_system(mdl, 0);
fig = novo(COL, 6.4);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'tight', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, sim_res(2).tY, sim_res(2).Y, 'Color', cores.c);
plot(ax, sim_res(1).tR, sim_res(1).R, 'Color', cores.r); plot(ax, sim_res(1).tY, sim_res(1).Y, 'Color', cores.y);
grid(ax, 'on'); ylabel(ax, '[ºC]'); ylim(ax, PO + [-12 12]); xlim(ax, [0 3600]); xticklabels(ax, {}); xline(ax, [1000 1800 3000], ':');
legend(ax, 'Y sem ObsW', 'R', 'Y com ObsW', 'Location', 'northoutside', 'NumColumns', 3, 'Box', 'off');
ax = nexttile(tl); hold(ax, 'on');
stairs(ax, sim_res(1).tUs, 100*sim_res(1).Us/Sat, 'Color', cores.b); stairs(ax, sim_res(1).tWe, 100*sim_res(1).We/Sat, 'Color', cores.g);
grid(ax, 'on'); ylabel(ax, '[% PWM]'); xlabel(ax, 'tempo [s]'); xlim(ax, [0 3600]); xline(ax, [1000 1800 3000], ':');
legend(ax, 'U_s', 'W_e', 'Location', 'northoutside', 'NumColumns', 2, 'Box', 'off');
salva(fig, fullfile(saida, 'sim_obsw.pdf'));

%%%%%%%%%%%%%%%%%%%%
% 3) Ensaio final de 03/12 (cooler 50 +/- 10 %), com a temperatura estimada pelo observador
csv = fullfile(raiz, 'src', 'closed_loop_test-ss', 'csv', 'prj2_response_2026-12-03T21-07-40.csv');
D = readmatrix(csv, 'CommentStyle', '#'); D = D(all(~isnan(D(:,1:3)), 2), :);
te = D(:,1); Re = D(:,2); Te = D(:,3); Tae = D(:,4); duty = 100*D(:,8)/65535; Wee = 100*D(:,9)/65535; Wc = 100*D(:,13)/65535; Ye = D(:,10);
fig = novo(PAG, 6.6);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'tight', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, te, Re, 'Color', cores.r); plot(ax, te, Te, 'Color', cores.y); plot(ax, te, Ye, '--', 'Color', cores.b); plot(ax, te, Tae, 'Color', cores.g);
grid(ax, 'on'); ylabel(ax, '[ºC]'); xlim(ax, [0 3600]); ylim(ax, [25 72]); xticklabels(ax, {}); xline(ax, [1000 1800 3000], ':');
legend(ax, 'R', 'T', 'T estimada (observador)', 'T_a', 'Location', 'northoutside', 'NumColumns', 4, 'Box', 'off');
ax = nexttile(tl); hold(ax, 'on');
stairs(ax, te, duty, 'Color', cores.b); stairs(ax, te, Wee, 'Color', [0.2 0.6 0.2]); stairs(ax, te, Wc, 'Color', cores.c);
grid(ax, 'on'); ylabel(ax, '[%]'); xlabel(ax, 'tempo [s]'); xlim(ax, [0 3600]); xline(ax, [1000 1800 3000], ':');
legend(ax, 'duty do aquecedor', 'W_e estimado', 'W (cooler)', 'Location', 'northoutside', 'NumColumns', 3, 'Box', 'off');
salva(fig, fullfile(saida, 'ensaio_0312.pdf'));

% 4) Degrau de 2800 s: ensaio x simulação, com a faixa do ts (5 % do degrau: +/- 0,5 ºC)
fig = novo(COL, 4.6); ax = axes(fig); hold(ax, 'on');
j = te >= 2780 & te <= 3000; js = sim_res(1).tY >= 2780 & sim_res(1).tY <= 3000;
plot(ax, sim_res(1).tY(js) - 2800, sim_res(1).Y(js), 'Color', cores.b);
plot(ax, te(j) - 2800, Te(j), 'Color', cores.y); stairs(ax, te(j) - 2800, Re(j), 'Color', cores.r);
yline(ax, 65 + [-0.5 0.5], '--', 'Color', cores.g); xline(ax, 100, ':');
grid(ax, 'on'); xlim(ax, [-20 200]); ylim(ax, [53 69]); xlabel(ax, 'tempo desde o degrau [s]'); ylabel(ax, '[ºC]');
legend(ax, 'simulação', 'ensaio', 'R', '\pm0,5 ºC (5 %)', 'Location', 'southeast', 'Box', 'off');
salva(fig, fullfile(saida, 'degrau_2800.pdf'));

%%%%%%%%%%%%%%%%%%%%
function fig = novo(largura, altura)
fig = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [2 2 largura altura], 'Color', 'w');
theme(fig, 'light');
set(fig, 'DefaultAxesFontSize', 7, 'DefaultLegendFontSize', 6.5, 'DefaultLineLineWidth', 0.8);
end

function salva(fig, arq)
if ~exist(fileparts(arq), 'dir'), mkdir(fileparts(arq)); end
exportgraphics(fig, arq, 'ContentType', 'vector');
close(fig);
fprintf('figura salva: %s\n', arq);
end

function registra(mdl)
% liga o registro de R, Y, Us e We (só na memória), como registra_sinais em Prj2CDig_p2_simulink.m
proc = find_system(mdl, 'SearchDepth', 1, 'RegExp', 'on', 'Name', '^Processo');
sinais = { 'R',   [mdl '/Manual Switch4']
           'Y',   proc{1}
           'Us',  [mdl '/Sat.']
           'We',  [mdl '/ObsW'] };
for i = 1:size(sinais, 1)
    ph = get_param(sinais{i,2}, 'PortHandles');
    set_param(ph.Outport(1), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', sinais{i,1});
end
end
