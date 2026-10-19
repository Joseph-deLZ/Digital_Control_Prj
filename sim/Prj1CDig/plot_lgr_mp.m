function plot_lgr_mp(G, C, Mp, Tp, lim)
% plot_lgr_mp  LGR de C*G com a fronteira de sobrepasso como linha.
%
%   plot_lgr_mp(G, C, Mp, Tp, lim)
%
%   G, C : planta e controlador (contínuos ou discretos, mesmo Ts)
%   Mp   : sobrepasso especificado (ex.: 0.30)
%   Tp   : tempo de pico especificado em s (marca o polo desejado)
%   lim  : [xmin xmax ymin ymax] dos eixos
%
% Alternativa à região sombreada do sisotool: desenha só a linha de
% zeta constante (Mp), o polo desejado e os polos de malha fechada do
% ganho atual de C. Em tempo contínuo, o atraso é aproximado por Padé.

Ts = G.Ts;

zeta = -log(Mp)/sqrt(pi^2 + log(Mp)^2);
wd   = pi/Tp;
wn   = wd/sqrt(1 - zeta^2);
sd   = -zeta*wn + 1j*wd;

% Separa C = K*Cn, com Cn de ganho unitário, para o LGR em função de K
[zc, pc, K] = zpkdata(zpk(C), 'v');
Cn = zpk(zc, pc, 1, Ts);

if Ts == 0
    L = pade(Cn*G, 3);
else
    L = absorbDelay(Cn*G);   % z^-n vira polos em z = 0
end

rlocus(L, 'b'), hold on
pmf = rlocus(L, K);          % polos de malha fechada com o ganho atual

% Linha de zeta constante: s = wn*(-zeta + j*sqrt(1-zeta^2)), wn >= 0
w = linspace(0, 4*wn, 400);
sl = w*(-zeta + 1j*sqrt(1 - zeta^2));
if Ts == 0
    linha = sl;  pd = sd;
else
    w = linspace(0, pi/(Ts*sqrt(1 - zeta^2)), 400);
    linha = exp(w*(-zeta + 1j*sqrt(1 - zeta^2))*Ts);  pd = exp(sd*Ts);
end

hL = plot(real(linha), imag(linha), 'k--', real(linha), -imag(linha), 'k--', 'LineWidth', 1.2);
hP = plot(real(pmf), imag(pmf), 'ms', 'MarkerSize', 7, 'MarkerFaceColor', 'm');
hD = plot(real([pd conj(pd)]), imag([pd conj(pd)]), 'kp', 'MarkerSize', 16, 'LineWidth', 1.2);

if Ts ~= 0   % círculo unitário
    t = linspace(0, 2*pi, 400);
    plot(cos(t), sin(t), ':k')
end

axis(lim)
legend([hL(1) hD hP], sprintf('Mp = %.0f %%  (\\zeta = %.3f)', 100*Mp, zeta), ...
       'polo desejado', 'polos de malha fechada', 'Location', 'northwest')
hold off
end
