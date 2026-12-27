clc;
close all;
rng(42);

fs = 1000;
Tc = 1;
t = 0:1/fs:Tc-1/fs;
N_samples = length(t);
f1 = 50;f2 = 150;
B = f2-f1;
% fc = (f1 + f2) / 2;
fc = 1000;
c = 1500;
lambda = c/fc;


x = chirp(t,f1,Tc,f2);

N_chirps = 128;
R0 = 150;
v_target = .05; % m/s
Beat_matrix = zeros(N_chirps,N_samples);


for i=1:N_chirps
    Rinst = R0 + v_target * (i - 1) * Tc;
    tau = 2*Rinst/c;
    doppler_phase_deg = rad2deg(4 * pi * v_target * (i - 1) * Tc / lambda);
    y = chirp(t-tau,f1,Tc,f2, 'linear', doppler_phase_deg);
    y(t < tau) = 0;
    beat = x .* y + 0.05 * randn(1, N_samples);
    Beat_matrix(i,:) = lowpass(beat, B, fs);
end    

% 1. Windowing (both fast-time and slow-time)
win_fast = hamming(N_samples)';
win_slow = hamming(N_chirps);
Beat_win = Beat_matrix .* win_slow .* win_fast;

% 2. Sequential 1D FFTs: Range (dim 2) -> Doppler (dim 1)
Range_fft  = fft(Beat_win, [], 2);
Range_pos  = Range_fft(:, 1:N_samples/2);              % Positive range frequencies
Range_dopp = fftshift(fft(Range_pos, [], 1), 1);       % Centered Doppler axis

% 3. 2D CA-CFAR Detection
Out = CFAR_2D(Range_dopp);

% 4. Physical Axes
f_axis     = (0 : N_samples/2 - 1) * (fs / N_samples);
range_axis = (c * f_axis * Tc) / (2 * B);
fd_axis    = (-N_chirps/2 : N_chirps/2 - 1) * (1 / (N_chirps * Tc));
vel_axis   = (lambda * fd_axis) / 2;

% Plot Range-Doppler Map with CFAR Detections Overlaid
figure;
imagesc(range_axis, vel_axis, 20*log10(abs(Range_dopp) + eps));
axis xy; colorbar; hold on;
[det_r, det_c] = find(Out);
plot(range_axis(det_c), vel_axis(det_r), 'ro', 'MarkerSize', 10, 'LineWidth', 2);
xlabel('Range (m)'); ylabel('Velocity (m/s)');
title('Range-Doppler Map with 2D CA-CFAR Detections');
xlim([0 400]);