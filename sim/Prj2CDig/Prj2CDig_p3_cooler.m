% Prj2CDig_p3_cooler
%
% Part 2: the design of Prj2CDig_p1_projeto.m on the plant with the cooler on,
% the one the bench measures:
%   - plant with the cooler at W0: 2nd order ARX with a delay of 3 samples,
%     fitted on the test of 28/11 17h13 (3020-3600 s, cooler at W0);
%   - cooler triangle: input-equivalent disturbance, harmonics k = 1..7 of w0
%     from the same test (2550-2800 s). It scales with T - Ta; the odd
%     harmonics scale with the amplitude A of the triangle and the even ones
%     with A^2 (A relative to the 25 % of that test);
%   - control law of src/main_prj2.cpp (anti-windup and ObsW on) in
%     deviations from R = 55 ºC, validated against the tests of 28/11 17h13
%     and 20h48;
%   - bench prediction for the design of p1, with the cooler at 50 +/- 10 %
%     as the firmware now runs it;
%   - sweep where zeta, wn, tau_nb and obs_mult of p1 were chosen.
% Metrics as prj2_serial_logger.m: step of R at 2800 s, Mp (global maximum),
% Tr (10-90 %, by samples; NaN if it never reaches 90 %), ts (5 % of the step) up to 3000 s.
%
% Runs Prj2CDig_p1_projeto.m first if its design is not in the workspace.

if ~exist('K', 'var') || ~exist('L', 'var')
    run(fullfile(fileparts(mfilename('fullpath')), 'Prj2CDig_p1_projeto.m'));
end

H       = 1:7;   % harmonics of w0 in the cooler disturbance
N_SEEDS = 20;    % realizations of the T noise
mdl = struct('Aa', Aa, 'Ba', Ba, 'Pha', Pha, 'Ca', Ca, 'Bo', [Gam_p; 0; 0], 'Ts', Ts, ...
             'Tp1', Tp1, 'Tp2', Tp2, 'Tz', Tz, 'Kp', Kp);

%%%%%%%%%%%%%%%%%%%%
% Plant with the cooler, T noise and cooler disturbance, from 28/11 17h13
csv_dir = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'src', 'closed_loop_test-ss', 'csv');
d = read_test(fullfile(csv_dir, 'prj2_response_2026-11-28T17-13-17.csv'));

plant_cooler = arx2(d, [3020 3600]);
pc = roots([1, -plant_cooler(1:2)]);
fprintf('\nPlant with the cooler: gain %.2f C/pp, time constants %.1f and %.1f s\n', ...
        sum(plant_cooler(3:4))/(1 - sum(plant_cooler(1:2)))*655.35, -Ts./log(abs(pc)));

k   = d.t_s >= 1300 & d.t_s < 1800;
d2  = diff(d.T_C(k), 2);
sig = 1.4826*median(abs(d2 - median(d2)))/sqrt(6);   % std of the T noise, from the MAD of its 2nd differences
fprintf('T noise: std %.3f C\n', sig);

[y55, u55] = op_point(d);
Dk = disturbance(d, plant_cooler, [2550 2800], w0, Ts, H);
j  = d.t_s < 3005;  t = d.t_s(j);  R = d.R_C(j);   % time line up to the end of the metrics

%%%%%%%%%%%%%%%%%%%%
% Validation: the tests of 28/11 (cooler at 50 +/- 25 %), each with the gains
% it ran with, observer at 6x
fprintf('\nValidation (simulated ts: without noise | median of %d runs with noise)\n', N_SEEDS);
for f = ["17-13-17", "20-48-06"]
    [dv, c] = read_test(fullfile(csv_dir, "prj2_response_2026-11-28T" + f + ".csv"));
    jv = dv.t_s < 3005;  tv = dv.t_s(jv);  Rv = dv.R_C(jv);
    [y_op, u_op] = op_point(dv);
    dist = profile(tv, Dk*y_op/y55, 25, w0, H);
    o = observer(6, mdl);
    fprintf('  28/11 %s  measured:  Mp %4.1f %%, Tr %4.1f s, ts %3.0f s\n', f, step_metrics(tv, Rv, dv.T_C(jv)));
    fprintf('                  simulated: Mp %4.1f %%, Tr %4.1f s, ts %3.0f s | %3.0f s\n', ...
            step_metrics(tv, Rv, simulate(tv, Rv, plant_cooler, c, o, dist, y_op, u_op, 0, 0)), ...
            ts_noisy(tv, Rv, plant_cooler, c, o, dist, y_op, u_op, sig, N_SEEDS));
end

%%%%%%%%%%%%%%%%%%%%
% Bench prediction for the design of p1, cooler at 50 +/- 10 %
dist = profile(t, Dk, 10, w0, H);
c = struct('K', K, 'Ki', Ki, 'Nb', Nb);
o = struct('Pha', Pha, 'Bo', [Gam_p; 0; 0], 'L', L);
[mb, a_w0, duty_sd] = bench(t, R, plant_cooler, c, o, dist, y55, u55, sig, w0, H);
fprintf(['\nBench prediction for the design of p1 (cooler at 50 +/- 10 %%):\n' ...
         '  without noise: Mp %.1f %%, Tr %.1f s, ts %.0f s; error at w0 %.3f C\n' ...
         '  with noise: median ts %.0f s (%d runs); duty noise %.2f pp (std)\n'], ...
        mb, a_w0, ts_noisy(t, R, plant_cooler, c, o, dist, y55, u55, sig, N_SEEDS), N_SEEDS, duty_sd);

%%%%%%%%%%%%%%%%%%%%
% Sweep of the design choices of p1. Filters, with margin over the specs:
% nominal Mp <= 20 %, Tr <= 13 s, ts <= 80 s; bench without noise Mp <= 20 %,
% Tr <= 13 s, error at w0 < 0.3 C; stable at +/-10 %
n1 = Am*(1 - a1)*Kp;  n2 = Bm*(1 - a2)*Kp;
plant_model = [a1 + a2, -a1*a2, n1 + n2, -(n1*a2 + n2*a1)];   % the model of p1, in the form of plant_cooler
[ZE, WN, TN, OM] = ndgrid([0.4 0.5 0.6 0.7 0.8 0.9], [0.14 0.16 0.18 0.20 0.25 0.30], [15 20 25 Tp2 45], 4:2:12);
ok = zeros(0, 14);  n_specs = 0;
for i = 1:numel(ZE)
    c = controller(ZE(i), WN(i), TN(i), mdl);
    o = observer(OM(i), mdl);
    mn = step_metrics(t, R, simulate(t, R, plant_model, c, o, 0*t, y55, y55/Kp, 0, 0));
    if ~(mn(1) <= 20 && mn(2) <= 13 && mn(3) <= 80), continue, end
    [mb, a_w0, duty_sd] = bench(t, R, plant_cooler, c, o, dist, y55, u55, sig, w0, H);
    if ~(mb(1) <= 20 && mb(2) <= 13 && a_w0 < 0.3), continue, end
    n_specs = n_specs + 1;
    if max_pole(c, o, 0.1, mdl) >= 1, continue, end
    ok(end + 1, :) = [ZE(i) WN(i) TN(i) OM(i) mn mb ts_noisy(t, R, plant_cooler, c, o, dist, y55, u55, sig, N_SEEDS) ...
                      a_w0 duty_sd max_pole(c, o, 0.3, mdl)];  %#ok<SAGROW>
end
ok = sortrows(ok, [11 14 13]);   % median ts with noise, then |pole| at +/-30 %, then duty noise
fprintf(['\nSweep: %d designs, %d meet the filters, %d of them stable at +/-10 %% (and %d at +/-30 %%).\n' ...
         'Best first (median ts with noise, then |pole| at +/-30 %%, then duty noise):\n'], ...
        numel(ZE), n_specs, size(ok, 1), nnz(ok(:, 14) < 1));
fprintf('zeta    wn tau_nb obs | nominal Mp   Tr  ts | bench Mp   Tr  ts noisy | w0 err  duty | |pole| 30%%\n');
fprintf('%4.2f %5.2f %6.2f %2dx | %10.1f %4.1f %3.0f | %8.1f %4.1f %3.0f %5.0f | %6.3f %5.2f | %10.4f\n', ...
        ok(1:min(15, end), :).');

%%%%%%%%%%%%%%%%%%%%
function [d, c] = read_test(file)
% columns of a test logged by prj2_serial_logger.m, and the gains its firmware
% printed (line 11, "# Prj2CDig: ...")
d   = readtable(file, 'CommentStyle', '#');
txt = readlines(file);
g   = sscanf(char(extractAfter(txt(startsWith(txt, '# Prj2CDig:')), 'Nb = ')), '%f, Ki = %f, K = [%f %f %f %f]');
c   = struct('K', g(3:6).', 'Ki', g(2), 'Nb', g(1));
end

function th = arx2(d, win)
% [a1 a2 b0 b1] of y[k] = a1 y[k-1] + a2 y[k-2] + b0 u[k-3] + b1 u[k-4] + c by
% least squares over win; y = T - Ta (ºC), u = duty (counts)
y  = d.T_C - d.Taf_C;  u = d.duty_cycle;
k  = find(d.t_s >= win(1) & d.t_s < win(2));
th = [y(k-1) y(k-2) u(k-3) u(k-4) ones(size(k))] \ y(k);
th = th(1:4).';
end

function [y_op, u_op] = op_point(d)
% T - Ta and duty at R = 55 ºC with the cooler on its triangle (2700-2800 s)
k    = d.t_s >= 2700 & d.t_s < 2800;
y_op = mean(d.T_C(k) - d.Taf_C(k));
u_op = mean(d.duty_cycle(k));
end

function X = phasors(t, x, wins, w0, H)
% X with x ~ sum of real(X(h) exp(j h w0 t)) plus a quadratic trend per
% window, by least squares over the windows (one per row of wins)
M = zeros(numel(t), 0);  j = false(size(t));
for i = 1:size(wins, 1)
    m = t >= wins(i,1) & t < wins(i,2);  j = j | m;
    c = (t - mean(wins(i,:)))/100;
    M = [M, m, m.*c, m.*c.^2];  %#ok<AGROW>
end
M = [M, cos(t*H*w0), sin(t*H*w0)];
c = M(j,:) \ x(j);
n = 3*size(wins, 1);
X = c(n + H) - 1j*c(n + numel(H) + H);
end

function Dk = disturbance(d, plant, win, w0, Ts, H)
% input-equivalent disturbance of the cooler (counts), harmonic by harmonic,
% from y = G (u + d)
z  = exp(1j*H.'*w0*Ts);
Y  = phasors(d.t_s, d.T_C - d.Taf_C, win, w0, H);
U  = phasors(d.t_s, d.duty_cycle, win, w0, H);
Dk = Y.*(1 - plant(1)./z - plant(2)./z.^2)./(plant(3)./z.^3 + plant(4)./z.^4) - U;
end

function dist = profile(t, Dk, A, w0, H)
% cooler disturbance at the operating point while the triangle is on
% (1800-3000 s), for an amplitude A (%): odd harmonics scale with A, even ones
% with A^2, from the 25 % Dk was measured at
s    = (A/25).^(2 - mod(H, 2));
dist = (t >= 1800 & t < 3000).*real(exp(1j*t*H*w0)*(s.'.*Dk));
end

function c = controller(zeta, wn, tau_nb, mdl)
% K, Ki and Nb as in Prj2CDig_p1_projeto.m
sd = -zeta*wn + 1j*wn*sqrt(1 - zeta^2);
p  = [exp(mdl.Ts*[-1/tau_nb, -1/mdl.Tz, sd, conj(sd)]), 0];
Ka = acker(mdl.Aa, mdl.Ba, p);
c  = struct('K', Ka(1:4), 'Ki', -Ka(5), 'Nb', Ka(5)/(p(1) - 1));
end

function o = observer(obs_mult, mdl)
% observer of Prj2CDig_p1_projeto.m, poles at obs_mult times those of Prj2CDig_m.m
p = exp(mdl.Ts*obs_mult*[-1/mdl.Tp2, -1/mdl.Tz, -1/mdl.Tp1, -25/mdl.Tp1*[1+1i, 1-1i, 1]]);
o = struct('Pha', mdl.Pha, 'Bo', mdl.Bo, 'L', place(mdl.Pha', mdl.Ca', p)');
end

function [T, us] = simulate(t, R, plant, c, o, dist, y_op, u_op, sig, seed)
% control law of src/main_prj2.cpp in deviations from R = 55 ºC: the plant is
% driven by the duty plus the cooler disturbance, which scales with T - Ta; the
% duty saturates at 0 and 65535 counts, around the operating duty u_op. sig:
% std of the T noise (ºC)
n  = numel(t);  r = R - 55;
y  = zeros(n, 1);  us = zeros(n, 1);  w = zeros(n, 1);
rng(seed);  ym = sig*randn(n, 1);   % the measured y
K  = c.K;  Ki = c.Ki;  Nb = c.Nb;  Pha = o.Pha;  Bo = o.Bo;  L = o.L;
z  = zeros(6, 1);  xi = 0;
for k = 1:n
    if k > 4
        y(k) = plant(1)*y(k-1) + plant(2)*y(k-2) + plant(3)*(us(k-3) + w(k-3)) + plant(4)*(us(k-4) + w(k-4));
    end
    w(k)  = (1 + y(k)/y_op)*dist(k);
    ym(k) = ym(k) + y(k);
    U     = Nb*r(k) + Ki*xi - K*z(1:4) - z(5);
    us(k) = min(max(U, -u_op), 65535 - u_op);
    if us(k) == U, xi = xi + r(k) - ym(k); end   % anti-windup
    z = Pha*z + Bo*us(k) + L*(ym(k) - z(4));
end
T = 55 + ym;
end

function m = step_metrics(t, R, T)
% [Mp (%) Tr (s) ts (s)] of the step of R at 2800 s, as prj2_serial_logger.m:239-261
k0 = find(t >= 2800 - 5 & [false; diff(R) ~= 0], 1);
y0 = R(k0 - 1);  y1 = R(k0);
j  = t >= t(k0) & t < 3000;
tj = t(j) - t(k0);  s = (T(j) - y0)/(y1 - y0);
Tr = tj(find(s >= 0.9, 1)) - tj(find(s >= 0.1, 1));
if isempty(Tr), Tr = NaN; end
out = abs(s - 1) > 0.05;   % 5 % of the step, as prj2_serial_logger.m
if out(end), ts = Inf; elseif any(out), ts = tj(find(out, 1, 'last') + 1); else, ts = 0; end
m = [(max(s) - 1)*100, Tr, ts];
end

function ts = ts_noisy(t, R, plant, c, o, dist, y_op, u_op, sig, n)
% median ts (5 %) over n realizations of the T noise
ts = zeros(n, 1);
for s = 1:n
    m = step_metrics(t, R, simulate(t, R, plant, c, o, dist, y_op, u_op, sig, s));
    ts(s) = m(3);
end
ts = median(ts);
end

function [m, a_w0, duty_sd] = bench(t, R, plant, c, o, dist, y_op, u_op, sig, w0, H)
% on the plant with the cooler: metrics without noise; amplitude at w0 of
% T - R over 2150-2400 and 2550-2800 s (triangle on, R constant); std (pp) of
% the duty that the T noise alone causes at a constant R
T = simulate(t, R, plant, c, o, dist, y_op, u_op, 0, 0);
m = step_metrics(t, R, T);
X = phasors(t, T - R, [2150 2400; 2550 2800], w0, H);
a_w0 = abs(X(1));
[~, us] = simulate(t, 55 + 0*t, plant, c, o, 0*t, y_op, u_op, sig, 0);
duty_sd = std(us(201:end))/655.35;
end

function r = max_pole(c, o, err, mdl)
% largest |pole| of the loop, with the nominal controller and observer and Kp,
% Tp1 and Tp2 of the process off by up to +/- err (robustez of p1)
r = 0;  f = [1 - err, 1, 1 + err];
Ku = [-c.K, -1, 0];  Cp = [0 0 0 1];
for kp = f, for tp1 = f, for tp2 = f
    b1 = exp(-mdl.Ts/(mdl.Tp1*tp1));  b2 = exp(-mdl.Ts/(mdl.Tp2*tp2));
    am = (mdl.Tz - mdl.Tp1*tp1)/(mdl.Tp2*tp2 - mdl.Tp1*tp1);  bm = 1 - am;
    Ap = [b1 0 0 0; 0 b2 0 0; am*(1 - b1) bm*(1 - b2) 0 0; 0 0 1 0];
    Bp = mdl.Kp*kp*[1; 1; 0; 0];
    M = [Ap,       Bp*Ku,                               Bp*c.Ki
         o.L*Cp,   o.Pha + o.Bo*Ku - o.L*[0 0 0 1 0 0], o.Bo*c.Ki
         -Cp,      zeros(1,6),                          1];
    r = max(r, max(abs(eig(M))));
end, end, end
end
