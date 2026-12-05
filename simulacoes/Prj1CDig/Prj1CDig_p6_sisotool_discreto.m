% Prj1CDig_p6_sisotool_discreto
%
% Parte 6: projeto do controlador PI discreto no LGR, com modelo
% discretizado ZOH, utilizando o sisotool (Control System Designer).
%
%   a) Ts = Td/2 e discretização ZOH da planta
%   b) polo dominante desejado no plano z: condição de ângulo -> zero do PI,
%      condição de módulo -> ganho
%   c) ajuste fino no sisotool observando r->y, du->y e r->u
%
% C(z) = Kd*(z - c)/(z - 1)
%
% Grupo 8: P.O. = 60 ºC, Mp = 30 %, Tp = 30 s

clear; clc;

%%%%%%%%%%%%%%%%%%%%
% Modelo P2DZ identificado (mesmo de Prj1CDig_p4_sisotool.m)
% Identificação de 02/11 (ensaios/2_identificacao_prbs/
% system_identification_2026-11-02T19-12-58.m): 77 % treino, fit 93,5 %
Kp  = 0.0021229;
Tp1 = 308.43;
Tp2 = 33.25;
Td  = 4.508;
Tz  = 253.29;

s = tf('s');
G = Kp*(Tz*s + 1)/((Tp1*s + 1)*(Tp2*s + 1));
G.InputDelay = Td;

%%%%%%%%%%%%%%%%%%%%
% a) Amostragem e discretização ZOH
Ts = Td/2;                     % Td = 2*Ts -> atraso vira z^-2
Gz = c2d(G, Ts, 'zoh');
z  = tf('z', Ts);

fprintf('Ts = %.4f s\n', Ts);
zpk(Gz)

%%%%%%%%%%%%%%%%%%%%
% b) Especificações -> polo dominante desejado no plano z
Mp = 0.30;  % sobrepasso
Tp = 30;    % tempo de pico em s

zeta = -log(Mp)/sqrt(pi^2 + log(Mp)^2);
wd   = pi/Tp;
wn   = wd/sqrt(1 - zeta^2);
sd   = -zeta*wn + 1j*wd;
zd   = exp(sd*Ts);             % mapeamento z = e^(sTs)

fprintf('zeta = %.4f   wn = %.4f rad/s\n', zeta, wn);
fprintf('zd = %.4f %+.4fj   (|zd| = %.4f, angulo = %.2f graus)\n', ...
        real(zd), imag(zd), abs(zd), rad2deg(angle(zd)));

% Condição de ângulo: angle(C(zd)*Gz(zd)) = -180º
% C(z) = Kd*(z - c)/(z - 1)  ->  angle(zd - c) - angle(zd - 1) = phiC
Gzd   = evalfr(Gz, zd);
phiC  = wrapToPi(-pi - angle(Gzd));
theta = phiC + angle(zd - 1);  % ângulo do vetor (zd - c)

if theta <= 0 || theta >= pi
    error(['Especificação inalcançável com PI: o PI precisaria contribuir ' ...
           'com %.1f graus. Relaxe Tp ou Mp.'], rad2deg(phiC));
end

c  = real(zd) - imag(zd)/tan(theta);   % zero do PI em z = c
Kd = 1/abs((zd - c)/(zd - 1)*Gzd);     % condição de módulo

fprintf('fase do PI = %.2f graus  ->  zero em z = %.4f\n', rad2deg(phiC), c);
fprintf('Kd = %.4g\n', Kd);

% O posicionamento exato do polo dominante dá Mp ~ 51 %, pelo mesmo motivo
% da parte 4: zero de malha fechada do PI próximo do polo dominante.
% Ajuste (c), obtido por varredura de c e Kd (Mp ~ 18 %, Tp ~ 29 s, ts ~ 65 s):
% c = 0.89; Kd = 1550;

Cz = Kd*(z - c)/(z - 1);

% Forma paralela para implementação, integrador Forward Euler:
%   C(z) = KP + KI*Ts/(z - 1)  ->  KP = Kd,  KI*Ts = Kd*(1 - c)
%   u[k] = KP*e[k] + I[k],   I[k+1] = I[k] + KI*Ts*e[k]
% (o integrador não depende de e[k], o que evita laço algébrico com o
%  anti-windup no Simulink e no ESP32)
KP = Kd;
KI = Kd*(1 - c)/Ts;
fprintf('KP = %.4g   KI = %.4g\n', KP, KI);

%%%%%%%%%%%%%%%%%%%%
% c) Verificação das respostas e comparação com o PI contínuo da parte 4
% (ss evita os avisos de atraso discreto do feedback com tf)
Gss = ss(Gz);

C4 = 1550*(s + 0.06)/s;              % PI contínuo, design final da parte 4b
C4z = c2d(C4, Ts, 'tustin');          % mesmo PI, só discretizado

projetos = {'6 - discreto (sisotool)',  Cz
            '4b discretizado (Tustin)', C4z};

for i = 1:size(projetos, 1)
    C = projetos{i,2};
    info = stepinfo(feedback(C*Gss, 1));
    fprintf('%-26s Mp = %5.1f %%   Tp = %5.1f s   ts = %5.1f s   pico u = %.0f\n', ...
            projetos{i,1}, info.Overshoot, info.PeakTime, info.SettlingTime, ...
            max(step(feedback(C, Gss))));
end

figure(61)
subplot(3,1,1), step(feedback(Cz*Gss, 1), feedback(C4z*Gss, 1))
title('r \rightarrow y'), grid on, legend(projetos{:,1}, 'Location', 'southeast')
subplot(3,1,2), step(feedback(Gss, Cz), feedback(Gss, C4z))
title('du \rightarrow y'), grid on
subplot(3,1,3), step(feedback(Cz, Gss), feedback(C4z, Gss))
title('r \rightarrow u'), grid on

%%%%%%%%%%%%%%%%%%%%
% Abre o Control System Designer no plano z com o PI discreto inicial.
% Mesma configuração da parte 4: New Plot -> Step (r2y, du2y, r2u) e
% Design Requirements -> Percent overshoot = 30 no Root Locus.
% Reopens the saved session, if there is one; otherwise starts from the
% analytic PI above. To save: Control System tab -> Save Session, as
% design_sessions/ControlSystemDesignerSession_disc.mat
session_file = fullfile(fileparts(mfilename('fullpath')), 'design_sessions', ...
                        'ControlSystemDesignerSession_disc.mat');
if isfile(session_file)
    controlSystemDesigner(session_file)
else
    controlSystemDesigner('rlocus', Gz, Cz)
end
