function [detection] = CFAR_2D(signal)
%CFAR Summary of this function goes here
%   Detailed explanation goes here
T = 4;
G = 2;
detection = zeros(size(signal,1),size(signal,2));
sig_pow = abs(signal).^2;
N_train = (2*(T+G) + 1)^2 - (2*G + 1)^2;
Pfa = 1e-6;
alpha = N_train * (Pfa^(-1/N_train) - 1);

for j = T+G+1: size(signal,1)-(T+G)
for i = T+G+1: size(signal,2)-(T+G)

    Gr = i-G:i+G;
    Gc = j-G:j+G;
    Tr = i-(T+G):i+(T+G);
    Tc = j-(T+G):j+(T+G);

    Ta = sig_pow(Tc,Tr);
    Ga = sig_pow(Gc,Gr);
    
    T_noise = sum(Ta,"all");
    G_noise = sum(Ga,"all");

    noise_level = (T_noise-G_noise) / N_train;
    
    threshold = noise_level * alpha;
    
    if sig_pow(j,i)>threshold
        detection(j,i)=1;
    else 
        detection(j,i)=0;
    end
end

end
end