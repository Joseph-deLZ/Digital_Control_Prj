%clear; close all; clc;


% ===== PARAMETERS =====
Ts = 1;              % Sampling time = 1 second
fs = 1/Ts;           % Sampling frequency = 1 Hz
AlinhaFase =48; %  1  % 48;  %17
N =1024+AlinhaFase;    % Number of samples (power of 2 for better FFT)

if ~exist('Tp1') run("Prj2CDig_m.m")
    open Prj2CDig_Obs
end
sim Prj2CDig_Obs        % simula de 0 até (N-1 = 1024 + AlinhaFase)
                                      % Para obter  Wd - perturbação amostrada a 1 s

% ===== COMPUTE FFT OF abs(Wd) =====
Wm0=Wd(AlinhaFase:N-1)-mean(Wd(AlinhaFase:N-1));  % Pars alinhar a fase
Wm0=Wd(AlinhaFase:N-1);

N=N-AlinhaFase;
t = (0:N-1)*Ts;                 % Time vector (0 to 2047 seconds)

figure(1)
subplot(211)
plot(t,Wm0), ax=axis; ax(1:2)=[0 N-1]; axis(ax);
xlabel('t/[s]'),ylabel('W'),title('Perturbação amostrada Wd, Ts=1s, N=2048, triangular/senoidal/quadrada')
legend('Wm0(1:N)')


Wd_abs = abs(Wm0);    % Take absolute value of Wd
Y = fft(Wd_abs, N);  % FFT
Y_single = Y(1:N/2+1);       % Single-sided spectrum
Y_mag = abs(Y_single);       % Magnitude

% ===== FREQUENCY VECTOR IN rad/s =====
f_Hz = fs * (0:N/2) / N;     % Frequency in Hz
omega = 2*pi * f_Hz;         % Convert to rad/s

% ===== CONVERT TO dB =====
Y_dB = 20*log10(Y_mag + eps);        % Magnitude in dB

% Remove DC component (omega = 0) for log plot
omega_noDC = omega(2:end);
Y_dB_noDC = Y_dB(2:end);

% ===== FIND PEAKS =====

%[pks, locs] = findpeaks(Y_dB_noDC, 'MinPeakHeight', -30, 'MinPeakDistance', 15);
[pks, locs] = findpeaks(Y_dB_noDC, 'MinPeakHeight', 10, 'MinPeakDistance', 30);


% ===== FIGURE 1: dB vs log(rad/s) with Marked Peaks =====
%figure('Position', [100, 100, 1000, 700]);
subplot(212)

% Main plot: dB vs log(rad/s)
semilogx(omega_noDC, Y_dB_noDC, 'b-', 'LineWidth', 2.5);
hold on;

% Mark peaks with red circles
plot(omega_noDC(locs), pks, 'ro', 'MarkerSize', 12, 'LineWidth', 2.5, 'MarkerFaceColor', 'r');

% Annotate peaks with frequency values
for i = 1:length(locs)
    % Add text label above each peak
    text(omega_noDC(locs(i)), pks(i) + 3, ...
        sprintf('%.3f rad/s', omega_noDC(locs(i))), ...
        'HorizontalAlignment', 'center', ...
        'VerticalAlignment', 'bottom', ...
        'FontSize', 11, ...
        'FontWeight', 'bold', ...
        'Color', 'k', ...
        'BackgroundColor', [1 1 0.85]);
    
    % Add magnitude value below peak
    text(omega_noDC(locs(i)), pks(i) - 5, ...
        sprintf('%.1f dB', pks(i)), ...
        'HorizontalAlignment', 'center', ...
        'VerticalAlignment', 'top', ...
        'FontSize', 10, ...
        'Color', 'b');
end

% Formatting
xlabel('Frequency (rad/s) - Logarithmic Scale', 'FontSize', 14);
ylabel('Magnitude (dB)', 'FontSize', 14);
title(['FFT of |Wd| - dB vs log(rad/s), Ts = ' num2str(Ts) ' s'], 'FontSize', 16);
grid on;
grid minor;
legend('FFT Magnitude', 'Detected Peaks', 'Location', 'best', 'FontSize', 12);
hold off;

% Set x-axis limits to show relevant range
xlim([min(omega_noDC(omega_noDC>0.001)), max(omega_noDC)]);
ylim([min(Y_dB_noDC)-10, max(pks)+10]);

% ===== DISPLAY PEAK INFORMATION =====
fprintf('\n========== DETECTED PEAKS ==========\n');
fprintf('Peak #\tFrequency (rad/s)\tMagnitude (dB)\n');
fprintf('----------------------------------------\n');
for i = 1:length(locs)
    fprintf('%d\t\t%.4f\t\t%.2f\n', i, omega_noDC(locs(i)), pks(i));
end
fprintf('====================================\n\n');