% Prj1CDig_p4b_compara
%
% Parte 4b: comparação dos projetos do PI contínuo feitos no sisotool.
% Gera os degraus r->y, du->y e r->u de cada design, uma tabela com as
% características e salva figura + resultados em sim/Prj1CDig/resultados/.
%
% C(s) = K*(s + z)/s   ->   KP = K,  KI = K*z
%
% Grupo 8: P.O. = 60 ºC, Mp = 30 %, Tp = 30 s

clear; clc;

%%%%%%%%%%%%%%%%%%%%
% Modelo P2DZ identificado (mesmo de Prj1CDig_p4_sisotool.m)
% <<<<< substituir pelos valores finais da identificação >>>>>
Kp  = 0.0017888;
Tp1 = 41.65;
Tp2 = 10.55;
Td  = 4.865;
Tz  = 13.008;

s = tf('s');
G = Kp*(Tz*s + 1)/((Tp1*s + 1)*(Tp2*s + 1));
G.InputDelay = Td;

%%%%%%%%%%%%%%%%%%%%
% Designs guardados no sisotool (Store). Preencher z e K de cada um;
% designs com K = NaN são ignorados.
%           nome                    z        K
designs = { '1 - analítico (4a)',   0.126,   1452
            '2',                    0.10,    800
            '3',                    0.085,   1480
            '4 - ajustado (4b)',    0.07,    1750 };

designs = designs(~isnan([designs{:,3}]), :);
nD = size(designs, 1);

%%%%%%%%%%%%%%%%%%%%
% Simulação e características
tf_sim = 0:0.1:200;   % horizonte de simulação em s

Nome = strings(nD,1);
[z, K, KP, KI, Mp, Tpk, ts, pico_dy, pico_u] = deal(zeros(nD,1));

fig = figure(43); clf
theme(fig, "light")   % fundo claro na figura exportada, mesmo com MATLAB em tema escuro
for i = 1:nD
    Nome(i) = designs{i,1};
    z(i)    = designs{i,2};
    K(i)    = designs{i,3};
    C       = K(i)*(s + z(i))/s;

    T_ry = feedback(C*G, 1);   % referência -> saída
    T_dy = feedback(G, C);     % perturbação na entrada da planta -> saída
    T_ru = feedback(C, G);     % referência -> sinal do atuador

    y  = step(T_ry, tf_sim);
    yd = step(T_dy, tf_sim);
    u  = step(T_ru, tf_sim);

    info = stepinfo(y, tf_sim);
    KP(i) = K(i);   KI(i) = K(i)*z(i);
    Mp(i) = info.Overshoot;   Tpk(i) = info.PeakTime;   ts(i) = info.SettlingTime;
    pico_dy(i) = max(abs(yd));   pico_u(i) = max(u);

    subplot(3,1,1), plot(tf_sim, y,  'LineWidth', 1.2), hold on
    subplot(3,1,2), plot(tf_sim, yd, 'LineWidth', 1.2), hold on
    subplot(3,1,3), plot(tf_sim, u,  'LineWidth', 1.2), hold on
end

subplot(3,1,1), yline(1.30, '--k'), grid on
title('r \rightarrow y'), ylabel('y / ºC')
legend([Nome; "Mp = 30 %"], 'Location', 'southeast')
subplot(3,1,2), grid on, title('du \rightarrow y'), ylabel('y / ºC')
subplot(3,1,3), grid on, title('r \rightarrow u'), ylabel('\Deltau / PWM')
xlabel('Tempo / s')

resultados = table(Nome, z, K, KP, KI, Mp, Tpk, ts, pico_dy, pico_u);
disp(resultados)

%%%%%%%%%%%%%%%%%%%%
% Salva figura e tabela
pasta = fullfile(fileparts(mfilename('fullpath')), 'resultados');
if ~exist(pasta, 'dir'), mkdir(pasta); end

exportgraphics(fig, fullfile(pasta, 'p4b_comparacao.png'), 'Resolution', 200);
writetable(resultados, fullfile(pasta, 'p4b_resultados.csv'));
fprintf('Salvo em %s\n', pasta);
