clc; close all; clear;
rng(42);

% Radar Parameters
fs = 1000;
Tc = 1.0;
t  = 0:1/fs:Tc-1/fs;
N_samples = length(t);
f1 = 50; f2 = 150;
B  = f2 - f1;
c  = 1500;
fc = 1000;                      % Effective carrier frequency for Doppler (Hz)
lambda = c / fc;                % Wavelength = 1.5 m

A = 8;                          % 8-element ULA
d_over_lambda = 0.5;            % Half-wavelength spacing
N_chirps = 64;                  % Slow-time chirps

x = chirp(t, f1, Tc, f2);

% Target Ground Truth
R0         = 150;               % Range (m)
v_true     = 0.05;              % Velocity (m/s)
theta_true = 30;                % Angle of Arrival (deg)

% 1. Generate 3D Radar Cube (Chirps x Antennas x Fast-Time Samples)
Sensor_data = zeros(N_chirps, A, N_samples);
for ch = 1:N_chirps
    R_inst = R0 + v_true * (ch - 1) * Tc;
    tau = 2 * R_inst / c;
    doppler_deg = rad2deg(4 * pi * v_true * (ch - 1) * Tc / lambda);
    for sens = 1:A
        ula_deg = rad2deg((sens - 1) * 2 * pi * d_over_lambda * sind(theta_true));
        y = chirp(t - tau, f1, Tc, f2, 'linear', ula_deg - doppler_deg);
        y(t < tau) = 0;
        Sensor_data(ch, sens, :) = x .* y + 0.05 * randn(1, N_samples);
    end
end

% 2. Sequential Range FFT (dim 3) with Hamming Window, keep baseband (<= B)
win_fast = reshape(hamming(N_samples), 1, 1, N_samples);
Range_cube = fft(Sensor_data .* win_fast, [], 3);
f_axis = (0 : N_samples/2 - 1) * (fs / N_samples);
valid_bins = find(f_axis <= B);
Range_cube = Range_cube(:, :, valid_bins);
range_axis = (c * f_axis(valid_bins) * Tc) / (2 * B);

% 3. Sequential Doppler FFT (dim 1) with Hamming Window
win_slow = reshape(hamming(N_chirps), N_chirps, 1, 1);
RD_cube  = fftshift(fft(Range_cube .* win_slow, [], 1), 1);
fd_axis  = (-N_chirps/2 : N_chirps/2 - 1) * (1 / (N_chirps * Tc));
vel_axis = (lambda * fd_axis) / 2;

% 4. Locate Target Peak in Range-Doppler Map (non-coherently averaged across antennas)
RD_power = squeeze(mean(abs(RD_cube).^2, 2));
[~, idx] = max(RD_power(:));
[doppler_bin, range_bin] = ind2sub(size(RD_power), idx);

% 5. Spatial FFT Beamformer at Detected (Doppler, Range) Bin
snapshot = conj(squeeze(RD_cube(doppler_bin, :, range_bin)));
N_angle  = 512;
angle_axis = asind(linspace(-1, 1 - 2/N_angle, N_angle));
angle_spec = abs(fftshift(fft(snapshot, N_angle)));
[~, angle_bin] = max(angle_spec);

fprintf('--- 3D FMCW TARGET ESTIMATION ---\n');
fprintf('Range    — True: %.1f m   | Estimated: %.1f m\n',   R0,         range_axis(range_bin));
fprintf('|Vel|    — True: %.3f m/s | Estimated: %.3f m/s\n', v_true,     abs(vel_axis(doppler_bin)));
fprintf('AoA      — True: %.1f deg | Estimated: %.1f deg\n', theta_true, angle_axis(angle_bin));