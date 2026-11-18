% Prj1CDig_p5_simulink
%
% Parte 5: verificação do PI contínuo (projetado na parte 4) no Simulink,
% com saturação do atuador e comparação sem / com Anti-WindUp.
%
% Roda o Prj1CDig.slx duas vezes, registra R, Y, U, Us, Ta e W, calcula
% sobrepasso, ISE e tempo em saturação, e salva figura + tabela em
% sim/Prj1CDig/resultados/.
%
% Grupo 8: P.O. = 60 ºC, Mp = 30 %, Tp = 30 s

clear; clc;

%%%%%%%%%%%%%%%%%%%%
% Modelo P2DZ identificado (mesmo de Prj1CDig_p4_sisotool.m)
% Identificação de 02/11 (src/open_loop_test-prbs/
% system_identification_2026-11-02T19-12-58.m): 77 % treino, fit 93,5 %
Kp  = 0.0021229;
Tp1 = 308.43;
Tp2 = 33.25;
Td  = 4.508;
Tz  = 253.29;

% Forma modal usada pelo bloco Processo Térmico
Am = (Tz - Tp1)/(Tp2 - Tp1);
Bm = 1 - Am;

%%%%%%%%%%%%%%%%%%%%
% Controlador PI contínuo - design final da parte 4b
% C(s) = K*(s + z)/s  ->  KP = K,  KI = K*z
K  = 1550;
z  = 0.06;
KP = K;
KI = K*z;

%%%%%%%%%%%%%%%%%%%%
% Condições de simulação
Ta  = 28;          % temperatura ambiente em ºC
PO  = 60;          % ponto de operação em ºC
Sat = 2^16 - 1;    % PWM de 16 bits: Us em [0, 65535]

% Perturbação senoidal/triangular do cooler (bloco Ref2)
w0    = 0.09817477042468;   % rad/s. Período = 64 s
AmpW0 = 0.02*0.981/0.654;

fprintf('KP = %.4g   KI = %.4g   Sat = %d\n', KP, KI, Sat);
fprintf('U necessário no P.O. (regime, W = 0): %.0f\n', (PO - Ta)/Kp);

%%%%%%%%%%%%%%%%%%%%
% Registro dos sinais (só na memória; o .slx não é salvo)
mdl = 'Prj1CDig';
load_system(mdl);

proc = find_system(mdl, 'SearchDepth', 1, 'RegExp', 'on', 'Name', '^Processo');
sinais = { 'R',   [mdl '/Manual Switch4']
           'Y',   proc{1}
           'U',   [mdl '/Sum7']
           'Us',  [mdl '/0-Sat']
           'Ta',  [mdl '/Manual Switch3']
           'W',   [mdl '/Manual Switch5']
           'ISE', [mdl '/ISE.'] };
for i = 1:size(sinais, 1)
    ph = get_param(sinais{i,2}, 'PortHandles');
    set_param(ph.Outport(1), 'DataLogging', 'on', ...
              'DataLoggingNameMode', 'Custom', 'DataLoggingName', sinais{i,1});
end

aw_original = get_param([mdl '/Anti-WindUp'], 'sw');

%%%%%%%%%%%%%%%%%%%%
% Simulações: chave Anti-WindUp em '1' = sem, '0' = com
casos = {'sem Anti-WindUp', '1'
         'com Anti-WindUp', '0'};
res = struct();
for c = 1:2
    set_param([mdl '/Anti-WindUp'], 'sw', casos{c,2});
    out = sim(mdl, 'ReturnWorkspaceOutputs', 'on', ...
              'SignalLogging', 'on', 'SignalLoggingName', 'logsout');
    for i = 1:size(sinais, 1)
        sig = out.logsout.get(sinais{i,1}).Values;
        res(c).(sinais{i,1}) = sig.Data(:);
        res(c).t = sig.Time(:);
    end
end
set_param([mdl '/Anti-WindUp'], 'sw', aw_original);

%%%%%%%%%%%%%%%%%%%%
% Métricas
% A referência é uma onda quadrada de +/-5 ºC em torno do P.O. (período
% 800 s), começando em 55 ºC. O degrau de subida em t = 400 s (55 -> 65 ºC)
% ocorre antes do cooler ligar (t = 1000 s) e é usado para medir Mp e Tp.
% Y_pico_partida: máximo de Y no aquecimento inicial (0 a 400 s), onde o
% windup é mais visível.
Caso = string(casos(:,1));
[Y_pico_partida, Mp, Tpk, ISE, t_sat] = deal(zeros(2,1));
for c = 1:2
    t = res(c).t;   Y = res(c).Y;
    Y_pico_partida(c) = max(Y(t < 400));

    k = t >= 400 & t < 800;
    [Ymax, j] = max(Y(k));   tk = t(k);
    Mp(c)  = (Ymax - 65)/(65 - 55)*100;
    Tpk(c) = tk(j) - 400;

    ISE(c) = res(c).ISE(end);
    % tempo total com o atuador saturado (passo variável -> integra no tempo)
    t_sat(c) = trapz(t, double(abs(res(c).U - res(c).Us) > 1));
end
resultados = table(Caso, Y_pico_partida, Mp, Tpk, ISE, t_sat);
disp(resultados)

%%%%%%%%%%%%%%%%%%%%
% Figura: sem (esquerda) x com (direita) Anti-WindUp
fig = figure(51); clf
theme(fig, "light")
for c = 1:2
    t = res(c).t;
    subplot(3,2,c)
    plot(t, res(c).Ta, t, res(c).W, 'LineWidth', 1.1), grid on
    title(Caso(c)), ylabel('Ta, W / ºC'), legend('Ta', 'W', 'Location', 'southwest')

    subplot(3,2,c+2)
    plot(t, res(c).U, t, res(c).Us, 'LineWidth', 1.1), grid on
    yline([0 Sat], '--k'), ylabel('U, Us / PWM')
    ylim([-0.5 1.5]*Sat), legend('U', 'Us', 'Location', 'southwest')

    subplot(3,2,c+4)
    plot(t, res(c).R, 'k', t, res(c).Y, 'r', 'LineWidth', 1.1), grid on
    ylim([40 80]), ylabel('R, Y / ºC'), xlabel('Tempo / s')
    legend('R', 'Y', 'Location', 'southwest')
end

pasta = fullfile(fileparts(mfilename('fullpath')), 'resultados');
if ~exist(pasta, 'dir'), mkdir(pasta); end
exportgraphics(fig, fullfile(pasta, 'p5_antiwindup.png'), 'Resolution', 200);
writetable(resultados, fullfile(pasta, 'p5_resultados.csv'));

%%%%%%%%%%%%%%%%%%%%
% Versão compacta para o relatório (uma coluna do IFAC): sem x com
% Anti-WindUp sobrepostos, temperatura (acima) e PWM aplicado (abaixo)
fig2 = figure(52); clf
theme(fig2, "light")
fig2.Units = 'centimeters';
fig2.Position = [2 2 8.4 6];
tl = tiledlayout(fig2, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
cor = {[0.85 0.33 0.10], [0 0.45 0.74]};   % sem AW: laranja; com AW: azul

ax = nexttile(tl);
plot(ax, res(1).t, res(1).R, 'k', 'LineWidth', 0.8), hold(ax, 'on')
for c = 1:2
    plot(ax, res(c).t, res(c).Y, 'Color', cor{c}, 'LineWidth', 0.8)
end
for c = 1:2   % pico da partida de cada caso
    text(ax, 140, Y_pico_partida(c), ...
         strrep(sprintf('%.1f ºC', Y_pico_partida(c)), '.', ','), 'Color', cor{c})
end
hold(ax, 'off'), grid(ax, 'on'), xlim(ax, [0 3600]), ylim(ax, [45 85])
ylabel(ax, 'R, Y / ºC')
lg = legend(ax, 'R', 'sem AW', 'com AW', 'NumColumns', 3);
lg.Layout.Tile = 'north';   % legenda numa faixa acima dos gráficos

ax = nexttile(tl);
for c = 1:2
    plot(ax, res(c).t, 100*res(c).Us/Sat, 'Color', cor{c}, 'LineWidth', 0.6), hold(ax, 'on')
end
hold(ax, 'off'), grid(ax, 'on'), xlim(ax, [0 3600]), ylim(ax, [-5 105])
ylabel(ax, 'PWM aplicado / %'), xlabel(ax, 'Tempo / s')

set(findall(fig2, '-property', 'FontSize'), 'FontSize', 7)
exportgraphics(fig2, fullfile(pasta, 'p5_antiwindup_coluna.png'), 'Resolution', 300);
exportgraphics(fig2, fullfile(pasta, 'p5_antiwindup_coluna.pdf'), 'ContentType', 'vector');
fprintf('Salvo em %s\n', pasta);

% Para ver os scopes do modelo: open_system('Prj1CDig') e rode o sim.
% Ao fechar o modelo, NÃO salve (o registro de sinais foi ligado só aqui).
