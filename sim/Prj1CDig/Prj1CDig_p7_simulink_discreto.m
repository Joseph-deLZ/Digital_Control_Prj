% Prj1CDig_p7_simulink_discreto
%
% Parte 7: verificação do PI discreto (projetado na parte 6) no Simulink,
% com saturação do atuador e comparação sem / com Anti-WindUp.
%
% Gera Prj1CDig_d.slx a partir do Prj1CDig.slx (o original não é alterado):
%   - Zero-Order Hold (Ts) no erro que entra no PI -> e[k]
%   - Integrador contínuo trocado por Discrete-Time Integrator (Forward
%     Euler, Ts) -> C(z) = KP + KI*Ts/(z - 1)
% Como o PI passa a ser discreto, U e Us ficam constantes entre amostras
% (ZOH do atuador).
%
% Simula o PI contínuo da parte 5 (referência) e o discreto sem / com
% Anti-WindUp, e salva figuras + tabela em sim/Prj1CDig/resultados/.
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

Am = (Tz - Tp1)/(Tp2 - Tp1);
Bm = 1 - Am;

%%%%%%%%%%%%%%%%%%%%
% Controladores
Ts = Td/2;

% PI contínuo - design final da parte 4b: C(s) = K*(s + a)/s
KPc = 1550;
KIc = 1550*0.06;

% PI discreto - design final da parte 6c: C(z) = Kd*(z - c)/(z - 1)
Kd  = 1550;
c   = 0.89;
KPd = Kd;
KId = Kd*(1 - c)/Ts;

fprintf('Ts = %.4f s\n', Ts);
fprintf('contínuo: KP = %.4g  KI = %.4g\n', KPc, KIc);
fprintf('discreto: KP = %.4g  KI = %.4g\n', KPd, KId);

%%%%%%%%%%%%%%%%%%%%
% Condições de simulação (mesmas da parte 5)
Ta  = 28;          % temperatura ambiente em ºC
PO  = 60;          % ponto de operação em ºC
Sat = 2^16 - 1;    % PWM de 16 bits: Us em [0, 65535]

w0    = 0.09817477042468;   % rad/s. Período = 64 s
AmpW0 = 0.02*0.981/0.654;

KP = KPc;  KI = KIc;        % valores iniciais para carregar os modelos

%%%%%%%%%%%%%%%%%%%%
% Gera Prj1CDig_d.slx (versão discreta do Prj1CDig.slx)
pasta_mdl = fileparts(mfilename('fullpath'));
mdl_c = 'Prj1CDig';
mdl_d = 'Prj1CDig_d';

if ~exist(fullfile(pasta_mdl, [mdl_d '.slx']), 'file')
    load_system(mdl_c);
    save_system(mdl_c, fullfile(pasta_mdl, [mdl_d '.slx']));   % passa a ser mdl_d

    % Integrador contínuo -> Discrete-Time Integrator (Forward Euler)
    pos = get_param([mdl_d '/Integrator'], 'Position');
    delete_line(mdl_d, 'Switch/1', 'Integrator/1');
    delete_line(mdl_d, 'Integrator/1', 'Ki/1');
    delete_block([mdl_d '/Integrator']);
    add_block('simulink/Discrete/Discrete-Time Integrator', [mdl_d '/Integrador Discreto'], ...
              'IntegratorMethod', 'Integration: Forward Euler', ...
              'gainval', '1', 'SampleTime', 'Ts', 'Position', pos);
    add_line(mdl_d, 'Switch/1', 'Integrador Discreto/1', 'autorouting', 'on');
    add_line(mdl_d, 'Integrador Discreto/1', 'Ki/1', 'autorouting', 'on');

    % Amostrador (ZOH) no erro que entra no PI; o ISE continua no erro contínuo
    pos = get_param([mdl_d '/Sum8'], 'Position');
    delete_line(mdl_d, 'Sum8/1', 'P/1');
    delete_line(mdl_d, 'Sum8/1', 'Switch/1');
    add_block('simulink/Discrete/Zero-Order Hold', [mdl_d '/Amostrador Ts'], ...
              'SampleTime', 'Ts', 'Position', pos + [40 40 60 40]);
    add_line(mdl_d, 'Sum8/1', 'Amostrador Ts/1', 'autorouting', 'on');
    add_line(mdl_d, 'Amostrador Ts/1', 'P/1', 'autorouting', 'on');
    add_line(mdl_d, 'Amostrador Ts/1', 'Switch/1', 'autorouting', 'on');

    save_system(mdl_d);
    close_system(mdl_d);
    fprintf('Modelo %s.slx criado.\n', mdl_d);
end

%%%%%%%%%%%%%%%%%%%%
% Simulações
%           nome                       modelo  KP    KI    Anti-WindUp ('1' = sem, '0' = com)
casos = { 'contínuo com Anti-WindUp',  mdl_c,  KPc,  KIc,  '0'
          'discreto sem Anti-WindUp',  mdl_d,  KPd,  KId,  '1'
          'discreto com Anti-WindUp',  mdl_d,  KPd,  KId,  '0' };
nC = size(casos, 1);

nomes = {'R', 'Y', 'U', 'Us', 'Ta', 'W', 'ISE'};
res = struct();
for k = 1:nC
    mdl = casos{k,2};
    load_system(mdl);
    in = Simulink.SimulationInput(mdl);
    in = in.setVariable('KP', casos{k,3});
    in = in.setVariable('KI', casos{k,4});
    in = in.setBlockParameter([mdl '/Anti-WindUp'], 'sw', casos{k,5});
    in = in.setModelParameter('ReturnWorkspaceOutputs', 'on', ...
                              'SignalLogging', 'on', 'SignalLoggingName', 'logsout');
    in = in.setPreSimFcn(@(x) registra_sinais(mdl));
    out = sim(in);
    for i = 1:numel(nomes)
        sig = out.logsout.get(nomes{i}).Values;
        res(k).(nomes{i}) = sig.Data(:);
        res(k).(['t' nomes{i}]) = sig.Time(:);   % no discreto, U e Us têm passo Ts
    end
end

%%%%%%%%%%%%%%%%%%%%
% Métricas (mesmas da parte 5)
% Degrau de subida em t = 400 s (55 -> 65 ºC), antes do cooler ligar.
Caso = string(casos(:,1));
[Y_pico_partida, Mp, Tpk, ISE, t_sat] = deal(zeros(nC,1));
for k = 1:nC
    t = res(k).tY;   Y = res(k).Y;
    Y_pico_partida(k) = max(Y(t < 400));

    j = t >= 400 & t < 800;
    [Ymax, m] = max(Y(j));   tj = t(j);
    Mp(k)  = (Ymax - 65)/(65 - 55)*100;
    Tpk(k) = tj(m) - 400;

    ISE(k) = res(k).ISE(end);
    % tempo total com o atuador saturado
    t_sat(k) = trapz(res(k).tU, double(abs(res(k).U - res(k).Us) > 1));
end
resultados = table(Caso, Y_pico_partida, Mp, Tpk, ISE, t_sat);
disp(resultados)

%%%%%%%%%%%%%%%%%%%%
% Figura 1: discreto sem (esquerda) x com (direita) Anti-WindUp
fig1 = figure(71); clf
theme(fig1, "light")
for col = 1:2
    k = col + 1;
    subplot(3,2,col)
    plot(res(k).tTa, res(k).Ta, res(k).tW, res(k).W, 'LineWidth', 1.1), grid on
    ylim([-25 35]), title(Caso(k)), ylabel('Ta, W / ºC')
    legend('Ta', 'W', 'Location', 'southwest')

    subplot(3,2,col+2)
    stairs(res(k).tU, res(k).U, 'LineWidth', 1.1), hold on
    stairs(res(k).tUs, res(k).Us, 'LineWidth', 1.1), hold off, grid on
    yline([0 Sat], '--k'), ylabel('U, Us / PWM')
    ylim([-0.5 1.5]*Sat), legend('U', 'Us', 'Location', 'southwest')

    subplot(3,2,col+4)
    plot(res(k).tR, res(k).R, 'k', res(k).tY, res(k).Y, 'r', 'LineWidth', 1.1), grid on
    ylim([40 80]), ylabel('R, Y / ºC'), xlabel('Tempo / s')
    legend('R', 'Y', 'Location', 'southwest')
end

% Figura 2: contínuo x discreto no degrau de 400 s (efeito da amostragem)
fig2 = figure(72); clf
theme(fig2, "light")
janela = [380 520];
subplot(2,1,1)
plot(res(1).tY, res(1).Y, 'b', res(3).tY, res(3).Y, 'r', 'LineWidth', 1.2), hold on
plot(res(3).tR, res(3).R, 'k--'), hold off, grid on, xlim(janela), ylim([54 70])
yline(65 + 0.3*10, ':k', 'Mp = 30 %')
ylabel('Y / ºC'), legend(Caso(1), Caso(3), 'R', 'Location', 'southeast')
title('Degrau de referência 55 \rightarrow 65 ºC')
subplot(2,1,2)
plot(res(1).tUs, res(1).Us, 'b', 'LineWidth', 1.2), hold on
stairs(res(3).tUs, res(3).Us, 'r', 'LineWidth', 1.2), hold off, grid on
xlim(janela), ylabel('Us / PWM'), xlabel('Tempo / s')
legend(Caso(1), Caso(3), 'Location', 'northeast')

pasta = fullfile(pasta_mdl, 'resultados');
if ~exist(pasta, 'dir'), mkdir(pasta); end
exportgraphics(fig1, fullfile(pasta, 'p7_antiwindup_discreto.png'), 'Resolution', 200);
exportgraphics(fig2, fullfile(pasta, 'p7_continuo_x_discreto.png'), 'Resolution', 200);
writetable(resultados, fullfile(pasta, 'p7_resultados.csv'));
fprintf('Salvo em %s\n', pasta);

% Para ver os scopes: open_system('Prj1CDig_d'), defina KP = KPd; KI = KId;
% e rode o sim. Ao fechar, não salve se o registro de sinais estiver ligado.

%%%%%%%%%%%%%%%%%%%%
function registra_sinais(mdl)
% Liga o registro de R, Y, U, Us, Ta, W e ISE (só na memória).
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
end
