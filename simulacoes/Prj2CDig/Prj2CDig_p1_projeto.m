% Prj2CDig_p1_projeto
%
% Part 2, steps 2 to 4 of the roteiro: design of the state-space control with
% an integral channel and of the observer augmented with sinusoidal disturbances.
%   - P2DZ model of part 1 discretized with an exact ZOH, Ts = Td/2
%     (delay = 2 samples), in the modal form of Prj2CDig_m.m;
%   - controller augmented by the integral channel (Ackermann): one pole
%     cancelled by the zero of Nb, one on the zero of the process (-1/Tz), the
%     dominant pair of the specs and one pole at z = 0;
%   - observer augmented with the sinusoid generator at w0;
%   - robustness to model errors and the header include/prj2_ctrl_gains.h of
%     the firmware.
%
% Next: Prj2CDig_p2_simulink.m (simulations in Prj2CDig.slx) and
% Prj2CDig_p3_cooler.m (the plant with the cooler on, where zeta, wn, tau_nb
% and obs_mult below were chosen).
%
% Group 8, specs of part 2: P.O. = 60 ºC, Mp <= 25 %, Tr (10-90 %) <= 15 s,
% ts (5 % of the step) < 100 s; w0 = 0.098 rad/s

clear; clc;

%%%%%%%%%%%%%%%%%%%%
% P2DZ model of part 1 (identification of 02/11, around 60 ºC):
% y = T - Ta in ºC, u in counts of the 16 bit PWM
Kp  = 0.0021229;
Tp1 = 308.43;
Tp2 = 33.25;
Tz  = 253.29;
Td  = 4.508;

Am = (Tz - Tp1)/(Tp2 - Tp1);   % Y/U = Kp*(Am/(Tp1 s + 1) + Bm/(Tp2 s + 1))
Bm = 1 - Am;

Ts = Td/2;
w0 = 0.09817477042468;         % rad/s, period of 64 s

%%%%%%%%%%%%%%%%%%%%
% Specs and design choices
Mp_esp = 0.25;     % overshoot
Tr_esp = 15;       % s, rise time (10-90 %)
ts_esp = 100;      % s, settling time (5 % of the step)
ts_band = 0.05;    % ts band, as a fraction of the step (prj2_serial_logger.m: 5 % of 10 ºC)
% Dominant pair, pole cancelled by Nb and speed of the observer: chosen in
% Prj2CDig_p3_cooler.m among the designs that meet the specs with margin on
% this model and on the plant with the cooler on, where they are measured
% (shortest ts there, with noise; on a tie, smallest |pole| at +/-30 %)
zeta     = 0.5;
wn       = 0.20;   % rad/s
tau_nb   = 45;     % s: the closed loop pole at -1/tau_nb, cancelled by the zero of Nb
obs_mult = 6;      % poles of the observer: obs_mult times those of Prj2CDig_m.m

%%%%%%%%%%%%%%%%%%%%
% Discrete model: modal form with exact ZOH + 2 delays. The states are
% scaled so that both entries of B are Kp, the same form as the Euler model
% of Prj2CDig_m.m (there 1 - Ts/Tp1 and Am*Ts/Tp1 in place of a1 and
% Am*(1 - a1)). With Euler the zero of the process and the pole -1/Tp2 are
% not cancelled exactly, and ts goes past 100 s.
a1 = exp(-Ts/Tp1);
a2 = exp(-Ts/Tp2);
Phi_p = [a1          0           0 0
         0           a2          0 0
         Am*(1 - a1) Bm*(1 - a2) 0 0
         0           0           1 0];
Gam_p = [Kp; Kp; 0; 0];
C_p   = [0 0 0 1];

%%%%%%%%%%%%%%%%%%%%
% Controller augmented by the integral channel: xi[k+1] = xi[k] + r[k] - y[k]
%   u = -K x + Ki xi + Nb r
sd = -zeta*wn + 1j*wn*sqrt(1 - zeta^2);

Aa = [Phi_p zeros(4,1); -C_p 1];
Ba = [Gam_p; 0];
p  = [exp(Ts*[-1/tau_nb, -1/Tz, sd, conj(sd)]), 0];
Ka = acker(Aa, Ba, p);
confere_polos(eig(Aa - Ba*Ka), p, 'controlador');
K  = Ka(1:4);
Ki = -Ka(5);
Nb = -Ki/(p(1) - 1);   % zero of (Nb (z - 1) + Ki)/(z - 1) on p(1)

%%%%%%%%%%%%%%%%%%%%
% Augmented observer: the process gets Us + w, w = xs1 (sinusoid at w0)
Phi_s = [2*cos(w0*Ts) -1
         1             0];
Pha = [Phi_p Gam_p*[1 0]; zeros(2,4) Phi_s];
Ca  = [C_p 0 0];
ov  = -25/Tp1*[1+1i, 1-1i, 1];            % Vyshnegradsky, from Prj2CDig_m.m
o   = obs_mult*[-1/Tp2, -1/Tz, -1/Tp1, ov];
% place, as at the end of Prj2CDig_m.m: with 6 states acker is
% ill-conditioned (it warns "Pole locations are more than 10% in error"); L
% is the same to within ~1e-11
L   = place(Pha', Ca', exp(Ts*o))';
confere_polos(eig(Pha - L*Ca), exp(Ts*o), 'observador');
Lo  = L(5:6);

fprintf('Ts = %.4f s   zeta = %.4f   wn = %.4f rad/s   tau_nb = %.2f s   obs_mult = %g\n', ...
        Ts, zeta, wn, tau_nb, obs_mult);
disp('Polos do controlador (z):'), disp(p.')
disp('Polos do observador (z):'),  disp(exp(Ts*o).')
fprintf('K  = [%s]\nKi = %.6g   Nb = %.6g\nL  = [%s]\n', ...
        num2str(K, '%.6g  '), Ki, Nb, num2str(L.', '%.6g  '));

%%%%%%%%%%%%%%%%%%%%
% Check: nominal step r -> y (state feedback, no observer)
Acl = Aa - Ba*Ka;
Bcl = Ba*Nb + [0; 0; 0; 0; 1];
Tcl = ss(Acl, Bcl, [C_p 0], 0, Ts);
info = stepinfo(Tcl, 'RiseTimeLimits', [0.1 0.9], 'SettlingTimeThreshold', ts_band);
fprintf('Degrau nominal: Mp = %.1f %%, Tp = %.1f s, Tr = %.1f s, ts = %.1f s\n', ...
        info.Overshoot, info.PeakTime, info.RiseTime, info.SettlingTime);

%%%%%%%%%%%%%%%%%%%%
% Robustness: Kp, Tp1 and Tp2 of the process off by up to +/- erro
for erro = [0.1 0.3]
    [zmin, rmax] = robustez(Ts, Kp, Tp1, Tp2, Tz, K, Ki, L, Pha, [Gam_p; 0; 0], erro);
    fprintf('Erro de +/-%.0f %%: menor amortecimento = %.3f, maior |polo| = %.4f\n', ...
            100*erro, zmin, rmax);
end

%%%%%%%%%%%%%%%%%%%%
% Header of the firmware
raiz = fileparts(fileparts(fileparts(mfilename('fullpath'))));
escreve_header(fullfile(raiz, 'include', 'prj2_ctrl_gains.h'), K, Ki, Nb, L, [Gam_p; 0; 0], Pha, ...
               Kp, Tp1, Tp2, Tz, Td, Ts, Mp_esp, Tr_esp, ts_esp, zeta, wn, tau_nb, obs_mult, w0);

%%%%%%%%%%%%%%%%%%%%
function confere_polos(obtidos, desejados, nome)
% each desired pole has an obtained pole within 1e-6
erro = max(arrayfun(@(x) min(abs(obtidos - x)), desejados));
assert(erro < 1e-6, 'polos do %s fora do lugar (erro %.2g)', nome, erro);
fprintf('Polos do %s conferidos (erro máximo %.1e)\n', nome, erro);
end

function [zmin, rmax] = robustez(Ts, Kp, Tp1, Tp2, Tz, K, Ki, L, Pha, Bo, erro)
% Closed loop with the real process altered and the nominal controller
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

function escreve_header(arq, K, Ki, Nb, L, Bo, Pha, Kp, Tp1, Tp2, Tz, Td, Ts, Mp_esp, Tr_esp, ts_esp, ...
                        zeta, wn, tau_nb, obs_mult, w0)
fl  = @(x) [regexprep(sprintf('%.9g', x), '^(-?\d+)$', '$1.0') 'f'];   % 0 -> 0.0f: "0f" is not valid C
vec = @(v) ['{ ' strjoin(arrayfun(fl, v, 'UniformOutput', false), ', ') ' }'];
fid = fopen(arq, 'w', 'n', 'UTF-8');
fprintf(fid, '/* Gains of the state-space control with an integral channel and an observer of sinusoidal disturbances (Prj2CDig).\n');
fprintf(fid, ' * GENERATED by sim/Prj2CDig/Prj2CDig_p1_projeto.m: do not edit by hand.\n *\n');
fprintf(fid, ' * P2DZ model of 02/11: Kp = %g ºC/count, Tp1 = %g s, Tp2 = %g s, Tz = %g s, Td = %g s\n', Kp, Tp1, Tp2, Tz, Td);
fprintf(fid, ' * Ts = Td/2 = %.4f s, exact ZOH; w0 = %.4f rad/s\n', Ts, w0);
fprintf(fid, ' * specs: Mp <= %.0f %%, Tr (10-90 %%) <= %g s, ts (5 %%) < %g s\n', 100*Mp_esp, Tr_esp, ts_esp);
fprintf(fid, ' * design: zeta = %.4g, wn = %.4g rad/s, pole cancelled by Nb at -1/%.4g s, observer at %g x the poles of Prj2CDig_m.m\n *\n', ...
        zeta, wn, tau_nb, obs_mult);
fprintf(fid, ' * y = T - Ta (ºC), r = R - Ta (ºC), u in counts of the 16 bit PWM. At each sample:\n');
fprintf(fid, ' *   u     = PRJ2_NB r + PRJ2_KI xi - PRJ2_K z[0..3]\n');
fprintf(fid, ' *   U     = u - z[4]                      (z[4] = estimated disturbance, We; only with ObsW on)\n');
fprintf(fid, ' *   Us    = sat(U, 0, 65535)\n');
fprintf(fid, ' *   xi   += R - T                          (only if U == Us, with the anti-windup on)\n');
fprintf(fid, ' *   z     = PRJ2_PHA z + PRJ2_BO (Us + We - z[4]) + PRJ2_L (y - z[3])\n */\n');
fprintf(fid, '#ifndef PRJ2_CTRL_GAINS_H\n#define PRJ2_CTRL_GAINS_H\n\n');
fprintf(fid, '#define PRJ2_TS_S   %.6ff\n', Ts);
fprintf(fid, '#define PRJ2_NZ     6 // states of the observer: 4 of the process (z[3] = estimated y) + 2 of the sinusoid generator\n\n');
fprintf(fid, 'static const float PRJ2_K[4]  = %s;\n', vec(K));
fprintf(fid, 'static const float PRJ2_KI    = %s;\n', fl(Ki));
fprintf(fid, 'static const float PRJ2_NB    = %s;\n', fl(Nb));
fprintf(fid, 'static const float PRJ2_L[PRJ2_NZ]  = %s;\n', vec(L));
fprintf(fid, 'static const float PRJ2_BO[PRJ2_NZ] = %s;\n', vec(Bo));
fprintf(fid, 'static const float PRJ2_PHA[PRJ2_NZ][PRJ2_NZ] = {\n');
for i = 1:6, fprintf(fid, '    %s,\n', vec(Pha(i,:))); end
fprintf(fid, '};\n\n#endif // PRJ2_CTRL_GAINS_H\n');
fclose(fid);
fprintf('Header salvo em %s\n', arq);
end
