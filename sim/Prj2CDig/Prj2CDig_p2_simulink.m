% Prj2CDig_p2_simulink
%
% Part 2, step 5 of the roteiro: check of the design of
% Prj2CDig_p1_projeto.m in Prj2CDig.slx, in the 4 combinations with / without
% Anti-WindUp and with / without the disturbance observer (ObsW).
%
% Generates Prj2CDig_zoh.slx from Prj2CDig.slx (the original is not
% changed): the observer of the model uses the Euler discretization
% (gains Ts/Tp1, Ts/Tp2, Am*Ts/Tp1 and Bm*Ts/Tp2); in the copy these 4 gains
% become those of the exact ZOH, the model the design was made on.
%
% Metrics as in the roteiro: Mp, Tp, Tr and ts on the reference step at
% t = 2800 s (55 -> 65 ºC), ISE over 2100 < t < 3000 s. Figures and table in
% sim/Prj2CDig/resultados/.
%
% Run Prj2CDig_p1_projeto.m first (it leaves K, Ki, Nb, L and Lo in the workspace).
%
% Group 8, specs of part 2: P.O. = 60 ºC, Mp <= 25 %, Tr (10-90 %) <= 15 s,
% ts (5 % of the step) < 100 s; w0 = 0.098 rad/s

if ~exist('K', 'var') || ~exist('Lo', 'var')
    run(fullfile(fileparts(mfilename('fullpath')), 'Prj2CDig_p1_projeto.m'));
end

%%%%%%%%%%%%%%%%%%%%
% Simulation conditions (those of Prj2CDig_m.m, with our P.O. and PWM)
Ta    = 28;          % ºC
PO    = 60;         % ºC: the reference is PO +/- 5 ºC (square wave of 800 s)
Sat   = 2^16 - 1;    % 16 bit PWM
AmpW0 = 0.02*0.981/0.654;

% the process starts in equilibrium with Ta (in Prj2CDig_m.m it starts at 0 ºC)
x1i = Ta*Tp1;  x2i = Ta*Tp2;  xii = AmpW0;

%%%%%%%%%%%%%%%%%%%%
% Generates Prj2CDig_zoh.slx: gains of the observer from Euler -> exact ZOH
pasta_mdl = fileparts(mfilename('fullpath'));
mdl_o = 'Prj2CDig';
mdl   = 'Prj2CDig_zoh';
if ~exist(fullfile(pasta_mdl, [mdl '.slx']), 'file')
    load_system(mdl_o);
    save_system(mdl_o, fullfile(pasta_mdl, [mdl '.slx']));   % it becomes mdl
    troca = { 'Ts/Tp1',     '1 - exp(-Ts/Tp1)'
              'Ts/Tp2',     '1 - exp(-Ts/Tp2)'
              'Am*Ts/Tp1',  'Am*(1 - exp(-Ts/Tp1))'
              'Bm*Ts/Tp2',  'Bm*(1 - exp(-Ts/Tp2))' };
    for i = 1:size(troca, 1)
        % top level only: the continuous process uses other expressions
        b = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Gain', 'Gain', troca{i,1});
        assert(numel(b) == 1, 'esperava 1 bloco com ganho %s, achei %d', troca{i,1}, numel(b));
        set_param(b{1}, 'Gain', troca{i,2});
    end
    save_system(mdl);
    close_system(mdl);
    fprintf('Modelo %s.slx criado.\n', mdl);
end

%%%%%%%%%%%%%%%%%%%%
% Simulations. In the manual switches, '1' = the upper input: Anti-WindUp '1'
% = without (compares U with U), ObsW '1' = without (ground)
%           name                    Anti-WindUp  ObsW
casos = { 'com AW, com ObsW',       '0',         '0'
          'com AW, sem ObsW',       '0',         '1'
          'sem AW, com ObsW',       '1',         '0'
          'sem AW, sem ObsW',       '1',         '1' };
nC = size(casos, 1);

nomes = {'R', 'Y', 'U', 'Us', 'We', 'Ta', 'W'};
res = struct();
load_system(mdl);
for k = 1:nC
    in = Simulink.SimulationInput(mdl);
    in = in.setBlockParameter([mdl '/Anti-WindUp'], 'sw', casos{k,2});
    in = in.setBlockParameter([mdl '/ObsW'], 'sw', casos{k,3});
    in = in.setModelParameter('StopTime', '3600', 'ReturnWorkspaceOutputs', 'on', ...
                              'SignalLogging', 'on', 'SignalLoggingName', 'logsout');
    in = in.setPreSimFcn(@(x) registra_sinais(mdl));
    out = sim(in);
    for i = 1:numel(nomes)
        sig = out.logsout.get(nomes{i}).Values;
        res(k).(nomes{i}) = sig.Data(:);
        res(k).(['t' nomes{i}]) = sig.Time(:);
    end
end

%%%%%%%%%%%%%%%%%%%%
% Metrics
Caso = string(casos(:,1));
[Mp, Tp, Tr, ts, ISE, residuo] = deal(zeros(nC,1));
for k = 1:nC
    t = res(k).tY;  Y = res(k).Y;  R = interp1(res(k).tR, res(k).R, t, 'previous');
    [Mp(k), Tp(k), Tr(k), ts(k)] = metricas(t, Y, 2800, PO - 5, PO + 5);
    j = t >= 2100 & t < 3000;
    ISE(k) = trapz(t(j), (R(j) - Y(j)).^2);
    j = t >= 2500 & t < 2795;     % W oscillating, away from the changes of R
    residuo(k) = max(abs(R(j) - Y(j)));
end
resultados = table(Caso, Mp, Tp, Tr, ts, ISE, residuo);
disp(resultados)

%%%%%%%%%%%%%%%%%%%%
% Figure: with ObsW (left) x without ObsW (right), both with Anti-WindUp
fig = figure(21); clf
theme(fig, "light")
for col = 1:2
    k = col;
    subplot(3,2,col)
    plot(res(k).tTa, res(k).Ta, res(k).tW, res(k).W, 'LineWidth', 1.1), grid on
    title(Caso(k)), ylabel('Ta, W / ºC'), legend('Ta', 'W', 'Location', 'southwest')

    subplot(3,2,col+2)
    stairs(res(k).tU, res(k).U, 'LineWidth', 1.1), hold on
    stairs(res(k).tUs, res(k).Us, 'LineWidth', 1.1)
    stairs(res(k).tWe, res(k).We, 'LineWidth', 1.1), hold off, grid on
    yline([0 Sat], '--k'), ylabel('U, Us, We / PWM')
    legend('U', 'Us', 'We', 'Location', 'southwest')

    subplot(3,2,col+4)
    plot(res(k).tR, res(k).R, 'k', res(k).tY, res(k).Y, 'r', 'LineWidth', 1.1), grid on
    ylim(PO + [-15 15]), ylabel('R, Y / ºC'), xlabel('Tempo / s')
    legend('R', 'Y', 'Location', 'southwest')
end

pasta = fullfile(pasta_mdl, 'resultados');
if ~exist(pasta, 'dir'), mkdir(pasta); end
exportgraphics(fig, fullfile(pasta, 'p2_simulink.png'), 'Resolution', 200);
writetable(resultados, fullfile(pasta, 'p2_resultados.csv'));
fprintf('Salvo em %s\n', pasta);
close_system(mdl, 0);   % the signal logging marks the model as changed

%%%%%%%%%%%%%%%%%%%%
function [Mp, Tp, Tr, ts] = metricas(t, Y, t0, y0, y1)
% Mp, Tp, Tr (10-90 %) and ts (5 % of the step) of the step y0 -> y1 at t0, up to 3000 s
j = t >= t0 & t < 3000;
tj = t(j) - t0;  s = (Y(j) - y0)/(y1 - y0);
[smax, m] = max(s);
Mp = (smax - 1)*100;
Tp = tj(m);
Tr = tj(find(s >= 0.9, 1)) - tj(find(s >= 0.1, 1));
fora = abs(s - 1) > 0.05;   % 5 % of the step, as prj2_serial_logger.m
if fora(end), ts = Inf; elseif any(fora), ts = tj(find(fora, 1, 'last') + 1); else, ts = 0; end
end

function registra_sinais(mdl)
% Turns on the logging of R, Y, U, Us, We, Ta and W (in memory only)
proc = find_system(mdl, 'SearchDepth', 1, 'RegExp', 'on', 'Name', '^Processo');
sinais = { 'R',   [mdl '/Manual Switch4']
           'Y',   proc{1}
           'U',   [mdl '/ZOH']
           'Us',  [mdl '/Sat.']
           'We',  [mdl '/ObsW']
           'Ta',  [mdl '/Manual Switch3']
           'W',   [mdl '/Manual Switch5'] };
for i = 1:size(sinais, 1)
    ph = get_param(sinais{i,2}, 'PortHandles');
    set_param(ph.Outport(1), 'DataLogging', 'on', ...
              'DataLoggingNameMode', 'Custom', 'DataLoggingName', sinais{i,1});
end
end
