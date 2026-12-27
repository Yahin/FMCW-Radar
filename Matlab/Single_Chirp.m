clc; close all; clear;

% Radar Parameters
fs = 1000;
Tc = 1.0;
t  = 0:1/fs:Tc-1/fs;
N  = length(t);
f1 = 50; f2 = 150;
B  = f2 - f1;
c  = 1500;

% Target & Echo Generation
R_true = 150;                           % True target range (m)
tau = 2 * R_true / c;                   % Round-trip delay (s)

x = chirp(t, f1, Tc, f2);
y = chirp(t - tau, f1, Tc, f2);
y(t < tau) = 0;                         % Enforce causality

% Mixer (Dechirping) + IF Anti-Aliasing LPF
beat = x .* y;
beat_filtered = lowpass(beat, B, fs);

% Range FFT Verification
beat_fft = abs(fft(beat_filtered .* hamming(N)'));
f_axis   = (0 : N/2 - 1) * (fs / N);
[~, peak_bin] = max(beat_fft(1:N/2));

f_beat_meas = f_axis(peak_bin);
f_beat_exp  = (2 * B * R_true) / (c * Tc);
R_est       = (c * f_beat_meas * Tc) / (2 * B);

fprintf('Beat Freq — Expected: %.2f Hz | Measured: %.2f Hz\n', f_beat_exp, f_beat_meas);
fprintf('Range     — True: %.2f m     | Estimated: %.2f m\n', R_true, R_est);

figure;
subplot(2,1,1);
plot(t, beat_filtered); grid on;
title('Filtered IF Beat Signal'); xlabel('Time (s)'); ylabel('Amplitude');

subplot(2,1,2);
plot(f_axis, 20*log10(beat_fft(1:N/2) / max(beat_fft(1:N/2)) + eps)); grid on;
xlim([0 B]); ylim([-60 5]);
title(sprintf('Beat Spectrum (Peak = %.1f Hz -> Range = %.1f m)', f_beat_meas, R_est));
xlabel('Beat Frequency (Hz)'); ylabel('Normalized Magnitude (dB)');
