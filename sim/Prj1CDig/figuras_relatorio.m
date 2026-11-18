% figuras_relatorio
%
% Figuras compactas (uma coluna do template IFAC) para o relatório:
%   fig_lgr_continuo  - partes 4a x 4b: LGR (acima) e degrau r->y (abaixo)
%   fig_lgr_discreto  - partes 6b x 6c: idem, no plano z
% Salvas em sim/Prj1CDig/resultados/ em PDF (vetorial, para o LaTeX) e PNG.
%
% No LGR: estrela = polo desejado (calculado das especificações);
% quadrados = polos de malha fechada; x = polos e o = zeros de malha aberta.

clear; clc;

%%%%%%%%%%%%%%%%%%%%
% Modelo P2DZ identificado (mesmo de p4_sisotool_continuo.m)
% Identificação de 02/11 (src/open_loop_test-prbs/
% system_identification_2026-11-02T19-12-58.m): 77 % treino, fit 93,5 %
Kp  = 0.0021229;
Tp1 = 308.43;
Tp2 = 33.25;
Td  = 4.508;
Tz  = 253.29;

s = tf('s');
G = Kp*(Tz*s + 1)/((Tp1*s + 1)*(Tp2*s + 1));
G.InputDelay = Td;

Ts = Td/2;
Gz = c2d(G, Ts, 'zoh');
z  = tf('z', Ts);

Mp = 0.30;  Tp = 30;   % especificações

%%%%%%%%%%%%%%%%%%%%
% Projetos: analítico x final
casos = { 'fig_lgr_continuo', G, [-0.45 0.05 -0.2 0.2], ...
          {'(a) Analítico',  'zero -0,117;  K = 1451', 1451*(s + 0.1166)/s
           '(b) Final',      'zero -0,06;  K = 1550',  1550*(s + 0.06)/s}
          'fig_lgr_discreto', Gz, [0.6 1.05 -0.3 0.3], ...
          {'(a) Analítico',  'zero 0,799;  K_d = 1665', 1665*(z - 0.7986)/(z - 1)
           '(b) Final',      'zero 0,89;  K_d = 1550',  1550*(z - 0.89)/(z - 1)} };

pasta = fullfile(fileparts(mfilename('fullpath')), 'resultados');
if ~exist(pasta, 'dir'), mkdir(pasta); end

for k = 1:size(casos, 1)
    [nome, P, lim, proj] = casos{k,:};

    fig = figure(80 + k); clf
    theme(fig, "light")
    fig.Units = 'centimeters';
    fig.Position = [2 2 8.4 8.4];      % largura de uma coluna do IFAC
    tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    for j = 1:2
        C = proj{j,3};

        % LGR com a fronteira de Mp como linha
        ax = nexttile(tl, j);
        lgr_painel(ax, P, C, Mp, Tp, lim)
        title(ax, {proj{j,1}, proj{j,2}}, 'FontWeight', 'normal')
        if P.Ts == 0, xlabel(ax, 'Re(s)'), else, xlabel(ax, 'Re(z)'), end
        if j == 1
            if P.Ts == 0, ylabel(ax, 'Im(s)'), else, ylabel(ax, 'Im(z)'), end
        end

        % Degrau r->y com o sobrepasso medido
        ax = nexttile(tl, j + 2);
        T = feedback(C*P, 1);
        if P.Ts == 0
            t = 0:0.1:150;   y = step(T, t);       plot(ax, t, y, 'b', 'LineWidth', 1)
        else
            t = 0:Ts:150;    y = step(ss(T), t);   stairs(ax, t, y, 'b', 'LineWidth', 1)
        end
        info = stepinfo(y, t, 1);   % valor final 1: o integrador zera o erro em regime
        hold(ax, 'on')
        yline(ax, 1 + Mp, 'k--')
        plot(ax, info.PeakTime, info.Peak, 'ro', 'MarkerSize', 3, 'MarkerFaceColor', 'r')
        txt = sprintf('M_p = %.1f %%\nT_p = %.1f s', info.Overshoot, info.PeakTime);
        text(ax, 60, 0.45, strrep(txt, '.', ','))   % vírgula decimal, como no relatório
        hold(ax, 'off'), grid(ax, 'on')
        ylim(ax, [0 1.6]), xlim(ax, [0 150])
        xlabel(ax, 'Tempo / s')
        if j == 1, ylabel(ax, 'y  (degrau em r)'), end
    end

    set(findall(fig, '-property', 'FontSize'), 'FontSize', 7)
    exportgraphics(fig, fullfile(pasta, [nome '.pdf']), 'ContentType', 'vector');
    exportgraphics(fig, fullfile(pasta, [nome '.png']), 'Resolution', 300);
    fprintf('%s salvo em %s\n', nome, pasta);
end

%%%%%%%%%%%%%%%%%%%%
function lgr_painel(ax, P, C, Mp, Tp, lim)
% LGR de C*P desenhado ponto a ponto (controle total de fonte e marcadores)
Ts = P.Ts;
zeta = -log(Mp)/sqrt(pi^2 + log(Mp)^2);
wd = pi/Tp;  wn = wd/sqrt(1 - zeta^2);  sd = -zeta*wn + 1j*wd;

[zc, pc, K] = zpkdata(zpk(C), 'v');
Cn = zpk(zc, pc, 1, Ts);
if Ts == 0
    L = pade(Cn*P, 3);          % atraso por Padé de 3a ordem, como no sisotool
else
    L = absorbDelay(Cn*P);      % z^-n vira polos em z = 0
end

r = rlocus(L, [0 logspace(0, 6, 3000)]);   % ramos do LGR
pmf = rlocus(L, K);                        % polos de malha fechada com o ganho atual
[zl, pl] = zpkdata(L, 'v');

hold(ax, 'on')
plot(ax, real(r).', imag(r).', 'b', 'LineWidth', 0.6)
if Ts == 0
    pd = sd;
else
    pd = exp(sd*Ts);
    t = linspace(0, 2*pi, 400);   plot(ax, cos(t), sin(t), ':k')   % círculo unitário
end
plot(ax, real(pl), imag(pl), 'bx', 'MarkerSize', 5)
plot(ax, real(zl), imag(zl), 'bo', 'MarkerSize', 4)
plot(ax, real(pmf), imag(pmf), 'ms', 'MarkerSize', 4, 'MarkerFaceColor', 'm')
plot(ax, real([pd conj(pd)]), imag([pd conj(pd)]), 'kp', 'MarkerSize', 7)
xline(ax, 0, ':k'), yline(ax, 0, ':k')
hold(ax, 'off'), box(ax, 'on')
axis(ax, lim)
end
