% Prj1CDig_p4_sisotool
%
% Parte 4 do procedimento: projeto do controlador PI contínuo no LGR,
% utilizando o sisotool (Control System Designer).
%
%   a) posição inicial dos polos de malha fechada a partir de (zeta, wn)
%      e condição de ângulo -> zero do PI; condição de módulo -> ganho
%   b) ajuste fino do zero e do ganho no sisotool, observando
%      r->y (referência), du->y (perturbação) e r->u (atuador)
%
% Grupo 8: P.O. = 60 ºC, Mp = 30 %, Tp = 30 s

clear; clc;

%%%%%%%%%%%%%%%%%%%%
% Modelo P2DZ identificado (procest)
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
% a) Especificações -> polo dominante desejado
Mp = 0.30;  % sobrepasso
Tp = 30;    % tempo de pico em s

zeta = -log(Mp)/sqrt(pi^2 + log(Mp)^2);
wd   = pi/Tp;                 % Tp = pi/wd
wn   = wd/sqrt(1 - zeta^2);
sd   = -zeta*wn + 1j*wd;      % polo dominante desejado

fprintf('zeta = %.4f   wn = %.4f rad/s   sd = %.4f %+.4fj\n', ...
        zeta, wn, real(sd), imag(sd));

% Resposta em frequência da planta no polo desejado (atraso exato)
Gsd = Kp*(Tz*sd + 1)/((Tp1*sd + 1)*(Tp2*sd + 1))*exp(-Td*sd);

% Condição de ângulo: angle(C(sd)*G(sd)) = -180º
% C(s) = K*(s + z)/s  ->  angle(sd + z) - angle(sd) = phiC
phiC  = wrapToPi(-pi - angle(Gsd));     % contribuição de fase exigida do PI
theta = phiC + angle(sd);               % ângulo do vetor (sd + z)

if theta <= 0 || theta >= pi
    error(['Especificação inalcançável com PI: o PI precisaria contribuir ' ...
           'com %.1f graus. Relaxe Tp ou Mp.'], rad2deg(phiC));
end

z = zeta*wn + wd/tan(theta);            % zero do PI em s = -z

% Condição de módulo: |C(sd)*G(sd)| = 1
K = 1/abs((sd + z)/sd*Gsd);

fprintf('fase do PI = %.2f graus  ->  zero em s = -%.5f\n', rad2deg(phiC), z);
fprintf('K = %.4g\n', K);

% O posicionamento exato do polo dominante dá Mp ~ 47 %, pois o zero de
% malha fechada do PI (-z) fica próximo dele (o zero da planta, -1/Tz,
% praticamente cancela o polo lento -1/Tp1).
% Ajuste (b), obtido por varredura de z e K (Mp ~ 19 %, Tp ~ 30 s, ts ~ 61 s):
% z = 0.06; K = 1550;

C = K*(s + z)/s;

% Forma paralela, usada no Simulink (Prj1CDig.slx): C = KP + KI/s
KP = K;
KI = K*z;
fprintf('KP = %.4g   KI = %.4g   (Ti = KP/KI = %.2f s)\n', KP, KI, KP/KI);

%%%%%%%%%%%%%%%%%%%%
% b) Verificação das respostas antes de ir ao sisotool
T_ry  = feedback(C*G, 1);   % referência -> saída
T_dy  = feedback(G, C);     % perturbação na entrada da planta -> saída
T_ru  = feedback(C, G);     % referência -> sinal do atuador

info = stepinfo(T_ry);
fprintf('\nMalha fechada r->y: Mp = %.1f %%   Tp = %.1f s   ts = %.1f s\n', ...
        info.Overshoot, info.PeakTime, info.SettlingTime);
fprintf('Pico de u para degrau unitário em r: %.4g\n', max(step(T_ru)));

figure(41)
subplot(3,1,1), step(T_ry), title('r \rightarrow y'), grid on
subplot(3,1,2), step(T_dy), title('du \rightarrow y'), grid on
subplot(3,1,3), step(T_ru), title('r \rightarrow u'), grid on

%%%%%%%%%%%%%%%%%%%%
% Abre o Control System Designer com o PI inicial.
% No sisotool: New Plot -> Step -> IOTransfer_r2y, IOTransfer_du2y,
% IOTransfer_r2u; e no Root Locus clique direito -> Design Requirements
% -> New -> Percent overshoot / Damping ratio / Natural frequency.
% Reopens the saved session, if there is one; otherwise starts from the
% analytic PI above. To save: Control System tab -> Save Session, as
% design_sessions/ControlSystemDesignerSession_cont.mat
session_file = fullfile(fileparts(mfilename('fullpath')), 'design_sessions', ...
                        'ControlSystemDesignerSession_cont.mat');
if isfile(session_file)
    controlSystemDesigner(session_file)
else
    controlSystemDesigner('rlocus', G, C)
end
