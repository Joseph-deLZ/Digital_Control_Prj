% Prj2CDig_p1_projeto
%
% Parte 2, passos 2 a 4 do roteiro: projeto do controle no espaço de
% estados com canal I e do observador aumentado de perturbações senoidais.
%   - modelo P2DZ da parte 1 discretizado com ZOH exato, Ts = Td/2
%     (atraso = 2 amostras), na forma modal de Prj2CDig_m.m;
%   - controlador aumentado pelo canal I (Ackermann): um polo cancelado
%     pelo zero de Nb, um sobre o zero do processo (-1/Tz), o par dominante
%     das especificações e um polo em z = 0;
%   - observador aumentado com o gerador de senoide em w0;
%   - robustez a erros de modelo e o header src/prj2_ganhos.h do firmware.
%
% Depois: Prj2CDig_p2_simulink.m (simulações no Prj2CDig.slx).
%
% Grupo 8, especificações da parte 1: P.O. = 60 ºC, Mp = 30 %, Tp = 30 s; w0 = 0,098 rad/s

clear; clc;

%%%%%%%%%%%%%%%%%%%%
% Modelo P2DZ da parte 1 (identificação de 02/11, em torno de 60 ºC):
% y = T - Ta em ºC, u em contagens do PWM de 16 bits
Kp  = 0.0021229;
Tp1 = 308.43;
Tp2 = 33.25;
Tz  = 253.29;
Td  = 4.508;

Am = (Tz - Tp1)/(Tp2 - Tp1);   % Y/U = Kp*(Am/(Tp1 s + 1) + Bm/(Tp2 s + 1))
Bm = 1 - Am;

Ts = Td/2;
w0 = 0.09817477042468;         % rad/s, período de 64 s

%%%%%%%%%%%%%%%%%%%%
% Especificações e escolhas de projeto
Mp_esp   = 0.30;
Tp_esp   = 30;     % s, instante de pico
% Tp de projeto: o atraso de 2 amostras e o polo em z = 0 somam ~5 s ao
% pico medido (35,5 s com Tp = 30 s). Com 26 s o pico medido fica em 31 s,
% a amostra mais próxima de 30 s, e o ts cai de 105 para 90 s
Tp_proj  = 26;
obs_mult = 6;      % polos do observador: 6x os de Prj2CDig_m.m

%%%%%%%%%%%%%%%%%%%%
% Modelo discreto: forma modal com ZOH exato + 2 atrasos. Os estados são
% escalados para que as duas entradas de B sejam Kp, a mesma forma do
% modelo de Euler de Prj2CDig_m.m (lá 1 - Ts/Tp1 e Am*Ts/Tp1 no lugar de
% a1 e Am*(1 - a1)). Com Euler o zero do processo e o polo -1/Tp2 não são
% cancelados exatamente, e o ts passa de 100 s.
a1 = exp(-Ts/Tp1);
a2 = exp(-Ts/Tp2);
Phi_p = [a1          0           0 0
         0           a2          0 0
         Am*(1 - a1) Bm*(1 - a2) 0 0
         0           0           1 0];
Gam_p = [Kp; Kp; 0; 0];
C_p   = [0 0 0 1];

%%%%%%%%%%%%%%%%%%%%
% Controlador aumentado pelo canal I: xi[k+1] = xi[k] + r[k] - y[k]
%   u = -K x + Ki xi + Nb r
zeta = -log(Mp_esp)/sqrt(pi^2 + log(Mp_esp)^2);
wd   = pi/Tp_proj;               % Tp = pi/wd
wn   = wd/sqrt(1 - zeta^2);
sd   = -zeta*wn + 1j*wd;

Aa = [Phi_p zeros(4,1); -C_p 1];
Ba = [Gam_p; 0];
p  = [exp(Ts*[-1/Tp2, -1/Tz, sd, conj(sd)]), 0];
Ka = acker(Aa, Ba, p);
confere_polos(eig(Aa - Ba*Ka), p, 'controlador');
K  = Ka(1:4);
Ki = -Ka(5);
Nb = -Ki/(p(1) - 1);   % zero de (Nb (z - 1) + Ki)/(z - 1) sobre p(1)

%%%%%%%%%%%%%%%%%%%%
% Observador aumentado: o processo recebe Us + w, w = xs1 (senoide em w0)
Phi_s = [2*cos(w0*Ts) -1
         1             0];
Pha = [Phi_p Gam_p*[1 0]; zeros(2,4) Phi_s];
Ca  = [C_p 0 0];
ov  = -25/Tp1*[1+1i, 1-1i, 1];            % Vyshnegradsky, de Prj2CDig_m.m
o   = obs_mult*[-1/Tp2, -1/Tz, -1/Tp1, ov];
% place, como no fim de Prj2CDig_m.m: com 6 estados o acker é mal
% condicionado (avisa "Pole locations are more than 10% in error"); o L
% é o mesmo, a menos de ~1e-11
L   = place(Pha', Ca', exp(Ts*o))';
confere_polos(eig(Pha - L*Ca), exp(Ts*o), 'observador');
Lo  = L(5:6);

fprintf('Ts = %.4f s   zeta = %.4f   wn = %.3f rad/s\n', Ts, zeta, wn);
disp('Polos do controlador (z):'), disp(p.')
disp('Polos do observador (z):'),  disp(exp(Ts*o).')
fprintf('K  = [%s]\nKi = %.6g   Nb = %.6g\nL  = [%s]\n', ...
        num2str(K, '%.6g  '), Ki, Nb, num2str(L.', '%.6g  '));

%%%%%%%%%%%%%%%%%%%%
% Verificação: degrau nominal r -> y (realimentação de estados, sem observador)
Acl = Aa - Ba*Ka;
Bcl = Ba*Nb + [0; 0; 0; 0; 1];
Tcl = ss(Acl, Bcl, [C_p 0], 0, Ts);
info = stepinfo(Tcl, 'RiseTimeLimits', [0.1 0.9]);
fprintf('Degrau nominal: Mp = %.1f %%, Tp = %.1f s, Tr = %.1f s, ts = %.1f s\n', ...
        info.Overshoot, info.PeakTime, info.RiseTime, info.SettlingTime);

%%%%%%%%%%%%%%%%%%%%
% Robustez: Kp, Tp1 e Tp2 do processo errados em até +/- erro
for erro = [0.1 0.3]
    [zmin, rmax] = robustez(Ts, Kp, Tp1, Tp2, Tz, K, Ki, L, Pha, [Gam_p; 0; 0], erro);
    fprintf('Erro de +/-%.0f %%: menor amortecimento = %.3f, maior |polo| = %.4f\n', ...
            100*erro, zmin, rmax);
end

%%%%%%%%%%%%%%%%%%%%
% Header do firmware
raiz = fileparts(fileparts(fileparts(mfilename('fullpath'))));
escreve_header(fullfile(raiz, 'src', 'prj2_ganhos.h'), K, Ki, Nb, L, [Gam_p; 0; 0], Pha, ...
               Kp, Tp1, Tp2, Tz, Td, Ts, Mp_esp, Tp_esp, Tp_proj, wn, w0);

%%%%%%%%%%%%%%%%%%%%
function confere_polos(obtidos, desejados, nome)
% cada polo desejado tem um polo obtido a menos de 1e-6
erro = max(arrayfun(@(x) min(abs(obtidos - x)), desejados));
assert(erro < 1e-6, 'polos do %s fora do lugar (erro %.2g)', nome, erro);
fprintf('Polos do %s conferidos (erro máximo %.1e)\n', nome, erro);
end

function [zmin, rmax] = robustez(Ts, Kp, Tp1, Tp2, Tz, K, Ki, L, Pha, Bo, erro)
% Malha fechada com o processo real alterado e o controlador nominal
zmin = Inf; rmax = 0;
f = [1 - erro, 1, 1 + erro];
Ku = [-K, -1, 0];   % Us = Ku z + Ki xi (+ Nb r)
Cp = [0 0 0 1];
for kp = f, for tp1 = f, for tp2 = f
    b1 = exp(-Ts/(Tp1*tp1));  b2 = exp(-Ts/(Tp2*tp2));
    am = (Tz - Tp1*tp1)/(Tp2*tp2 - Tp1*tp1);  bm = 1 - am;
    Ap = [b1 0 0 0; 0 b2 0 0; am*(1 - b1) bm*(1 - b2) 0 0; 0 0 1 0];
    Bp = Kp*kp*[1; 1; 0; 0];
    M = [Ap,        Bp*Ku,                         Bp*Ki
         L*Cp,      Pha + Bo*Ku - L*[0 0 0 1 0 0], Bo*Ki
         -Cp,       zeros(1,6),                    1];
    ev = eig(M);
    rmax = max(rmax, max(abs(ev)));
    s = log(ev(abs(ev) > 1e-9))/Ts;
    s = s(abs(imag(s)) > 1e-6);
    if ~isempty(s), zmin = min(zmin, min(-real(s)./abs(s))); end
end, end, end
end

function escreve_header(arq, K, Ki, Nb, L, Bo, Pha, Kp, Tp1, Tp2, Tz, Td, Ts, Mp_esp, Tp_esp, Tp_proj, wn, w0)
fl  = @(x) [regexprep(sprintf('%.9g', x), '^(-?\d+)$', '$1.0') 'f'];   % 0 -> 0.0f: "0f" não é válido em C
vec = @(v) ['{ ' strjoin(arrayfun(fl, v, 'UniformOutput', false), ', ') ' }'];
fid = fopen(arq, 'w', 'n', 'UTF-8');
fprintf(fid, '/* Ganhos do controle no espaço de estados com canal I e observador de perturbações senoidais (Prj2CDig).\n');
fprintf(fid, ' * GERADO por sim/Prj2CDig/Prj2CDig_p1_projeto.m: não editar à mão.\n *\n');
fprintf(fid, ' * Modelo P2DZ de 02/11: Kp = %g ºC/contagem, Tp1 = %g s, Tp2 = %g s, Tz = %g s, Td = %g s\n', Kp, Tp1, Tp2, Tz, Td);
fprintf(fid, ' * Ts = Td/2 = %.4f s, ZOH exato; projeto: Mp = %.0f %%, Tp = %g s (projeto com %g s, wn = %.4f rad/s), w0 = %.4f rad/s\n *\n', Ts, 100*Mp_esp, Tp_esp, Tp_proj, wn, w0);
fprintf(fid, ' * y = T - Ta (ºC), r = R - Ta (ºC), u em contagens do PWM de 16 bits. A cada amostra:\n');
fprintf(fid, ' *   u     = PRJ2_NB r + PRJ2_KI xi - PRJ2_K z[0..3]\n');
fprintf(fid, ' *   U     = u - z[4]                      (z[4] = perturbação estimada, We; só com o ObsW ligado)\n');
fprintf(fid, ' *   Us    = sat(U, 0, 65535)\n');
fprintf(fid, ' *   xi   += R - T                          (só se U == Us, com o anti-windup ligado)\n');
fprintf(fid, ' *   z     = PRJ2_PHA z + PRJ2_BO (Us + We - z[4]) + PRJ2_L (y - z[3])\n */\n');
fprintf(fid, '#pragma once\n\n');
fprintf(fid, '#define PRJ2_TS_S   %.6ff\n', Ts);
fprintf(fid, '#define PRJ2_NZ     6 // estados do observador: 4 do processo (z[3] = y estimado) + 2 do gerador de senoide\n\n');
fprintf(fid, 'static const float PRJ2_K[4]  = %s;\n', vec(K));
fprintf(fid, 'static const float PRJ2_KI    = %s;\n', fl(Ki));
fprintf(fid, 'static const float PRJ2_NB    = %s;\n', fl(Nb));
fprintf(fid, 'static const float PRJ2_L[PRJ2_NZ]  = %s;\n', vec(L));
fprintf(fid, 'static const float PRJ2_BO[PRJ2_NZ] = %s;\n', vec(Bo));
fprintf(fid, 'static const float PRJ2_PHA[PRJ2_NZ][PRJ2_NZ] = {\n');
for i = 1:6, fprintf(fid, '    %s,\n', vec(Pha(i,:))); end
fprintf(fid, '};\n');
fclose(fid);
fprintf('Header salvo em %s\n', arq);
end
