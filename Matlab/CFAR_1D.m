function [detection] = CFAR_1D(signal)
%CFAR Summary of this function goes here
%   Detailed explanation goes here
T = 4;
G = 2;
sig_pow = abs(signal).^2;
detection = zeros(size(signal));
N_train = 2 * T;
Pfa = 1e-4;
alpha = N_train * (Pfa^(-1/N_train) - 1);

for i = T+G+1: size(signal,2)-(T+G+1)
    start_ind = i-(T+G);
    end_ind = i+(T+G); 
    TW_left = sig_pow(start_ind:i-G-1);
    TW_right = sig_pow(i+G+1:end_ind);
    
    noise_level = (sum(TW_left) + sum(TW_right))/N_train;
    threshold = noise_level * alpha;
    
    if sig_pow(i)>threshold
        detection(i)=1;
    end
end