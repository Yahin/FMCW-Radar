clc; close all; clear;

% Radar & ULA Parameters
fs = 1000;
Tc = 1.0;
t  = 0:1/fs:Tc-1/fs;
N_samples = length(t);
f1 = 50; f2 = 150;
B  = f2 - f1;
c  = 1500;
x  = chirp(t, f1, Tc, f2);

A = 8;                      % 8-element Uniform Linear Array (ULA)
d_over_lambda = 0.5;        % Half-wavelength element spacing (d = lambda/2)
R = 150;                    % Target range (m)
tau = 2 * R / c;
theta_true = 55;            % True Angle of Arrival (degrees)

% Deliberate hardware phase mismatch on channel 3 (+105 deg)
cal_error_deg = zeros(A, 1);
cal_error_deg(3) = 105;

Beat_matrix = zeros(A, N_samples);
for i = 1:A
    % Physics-derived inter-element phase shift: (2*pi*d/lambda) * sin(theta)
    phase_ula_deg = rad2deg((i - 1) * 2 * pi * d_over_lambda * sind(theta_true));
    y = chirp(t - tau, f1, Tc, f2, 'linear', phase_ula_deg + cal_error_deg(i));
    y(t < tau) = 0;
    Beat_matrix(i, :) = lowpass(x .* y, B, fs);
end

% 1. Range FFT along fast-time (columns) to isolate the target range bin
Range_fft = fft(Beat_matrix .* hamming(N_samples)', [], 2);
[~, target_bin] = max(mean(abs(Range_fft(:, 1:N_samples/2)), 1));

% 2. Extract complex spatial snapshot across the A antennas
% (Conjugate because mixing x*y puts the RX phase as -phi in the positive beat bin)
snapshot_uncal = conj(Range_fft(:, target_bin));

% 3. Apply Phase Calibration (remove known/measured channel phase error)
cal_weights  = exp(-1j * deg2rad(cal_error_deg));
snapshot_cal = snapshot_uncal .* cal_weights;

% 4. Spatial FFT Beamformer (zero-padded to 512 points for smooth angle grid)
N_angle = 512;
u = linspace(-1, 1 - 2/N_angle, N_angle);          % sin(theta) axis
angle_axis = asind(u);

spec_uncal = abs(fftshift(fft(snapshot_uncal, N_angle)));
spec_cal   = abs(fftshift(fft(snapshot_cal,   N_angle)));

[~, idx_uncal] = max(spec_uncal);
[~, idx_cal]   = max(spec_cal);
fprintf('True AoA: %.1f deg | Uncalibrated: %.1f deg | Calibrated: %.1f deg\n', ...
    theta_true, angle_axis(idx_uncal), angle_axis(idx_cal));

% 5. Plot Before vs. After Calibration
figure;
plot(angle_axis, 20*log10(spec_uncal / max(spec_uncal) + eps), 'r--', 'LineWidth', 1.5); hold on;
plot(angle_axis, 20*log10(spec_cal   / max(spec_cal)   + eps), 'b-',  'LineWidth', 2);
xline(theta_true, 'k:', 'LineWidth', 1.5);
grid on; ylim([-40 2]); xlim([-90 90]);
xlabel('Angle of Arrival (degrees)'); ylabel('Normalized Beam Pattern (dB)');
title('ULA Spatial Beamforming: Uncalibrated vs. Calibrated');
legend('Uncalibrated (+105° Ch3 error)', 'Calibrated', 'True AoA');