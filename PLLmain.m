%% ======================================================================
% Project : Analog Phase-Locked Loop (PLL) Simulation using MATLAB
% Name    : Chetan Kumar Kenche
% College : IIT Guwahati
% Date    : 29 November 2026
% File    : PLLmain.m
% Purpose : PLL parameters, simulation, lock verification and stability analysis.
% =======================================================================

clc;
clear all;
close all;

%%% Parameters %%%

fs     = 44.1*1e3;                        %Sampling rate
K_pd   = 1;                               %Phase detector gain
K_vco  = 2*pi*1e1;                        %VCO gain
f_vco  = 1e3;                              %VCO center frequency
M = 1;
N = 1;
f_in   = (f_vco + 10)/N;                      %Frequency of input signal


%%% Signal Input %%%

t      = 0:1/fs:2;                        %Simulation time
sig_in = sin(2*pi*f_in*t);                %Input signal
% sig_in = square(2*pi*f_in*t);

%%% Loop Filter Design Requirement data %%%

%Parameter design
K_pd_eff = K_pd/2;     
w_vco = 2*pi*f_vco;
w_3db = 0.05*w_vco;
w_T   = w_3db/1.624178246;
w2    = w_T/sqrt(10);
w3    = w_T*sqrt(10);
T1    = (K_vco*K_pd_eff/(N*sqrt(10)*w2^2));
T2    = 1/w2;
T3    = 1/w3;

num = [T2 1];                             %Numerator of loop filter transfer function
den = [T1*T3 T1 0];                       %Denominator of loop filter transfer function

%% PLL Function call %%

[vco_out,pd_out,lf_out,phi_vco] = PLL(sig_in,fs,num,den,K_vco,K_pd,f_vco,M,N);

%% Simulation Result Plots %%

figure(1);
plot(t,pd_out(1:length(t)));
title('Phase Detector Output');

figure(2);
plot(t,lf_out(1:length(t)));
title('Loop Filter Output');

figure(3);
plot(t,vco_out(1:length(t)));
title('VCO Output vs Input Signal')
grid on
hold on;
plot(t,sig_in,'r');
legend('Vco out','input Sine');
hold off;

figure(4);
subplot(3,1,1);
plot(t,sig_in,'r','LineWidth',1.2);
title('Input Signal');
xlabel('Time (s)');
ylabel('Amplitude');
grid on;
xlim([1.98 1.99]);
subplot(3,1,2);
plot(t,vco_out(1:length(t)),'b','LineWidth',1.2);
title('PLL Output');
xlabel('Time (s)');
ylabel('Amplitude');
grid on;
xlim([1.98 1.99]);
subplot(3,1,3);
vco_divided = sin(phi_vco(1:length(t))/N);
plot(t,sig_in,'r','LineWidth',1.2);
hold on;
plot(t,vco_divided,'b','LineWidth',1.2);
title('Input Signal vs PLL Output(/N)');
xlabel('Time (s)');
ylabel('Amplitude');
legend('Input Signal','VCO Output / N (Frequency)');
grid on;
xlim([1.98 1.99]);
hold off;
sgtitle('PLL Input and Output Signal Analysis');

%% PLL Lock Verification
n = length(t);
% Calculate instantaneous VCO frequency
f_vco_actual = f_vco + (K_vco/(2*pi))*lf_out(1:n);
% Calculate phase difference
f_target = N*f_in;
f_feedback = f_vco_actual/N;
input_phase = 2*pi*f_in*t;
phase_error = input_phase - phi_vco(1:n)/N;
% Wrap phase error between -pi and pi
phase_error = angle(exp(1i*phase_error));

figure(5);
% 1. Frequency tracking
subplot(3,1,1);
plot(t, f_vco_actual, 'b');
hold on;
yline(f_in, 'r--', 'Input Frequency');
grid on;
title('VCO Frequency Tracking');
xlabel('Time (s)');
ylabel('Frequency (Hz)');
% 2. Loop filter response
subplot(3,1,2);
plot(t, lf_out(1:n), 'b');
grid on;
title('Loop Filter Output');
xlabel('Time (s)');
ylabel('Control Voltage (V)');
% 3. Phase difference
subplot(3,1,3);
plot(t, phase_error, 'm');
grid on;
title('Phase Difference');
xlabel('Time (s)');
ylabel('Phase Error (rad)');
% Numerical check over the last 0.5 seconds
idx = t >= (t(end) - 0.5);
fprintf('Target frequency: %.3f Hz\n', f_in);
fprintf('Average VCO frequency: %.3f Hz\n', mean(f_vco_actual(idx)));
fprintf('VCO frequency variation (std): %.3f Hz\n',std(f_vco_actual(idx)));


%% PLL Frequency-Domain Analysis
F = tf(num,den);       % Loop filter transfer function

%% Open-loop and closed-loop PLL transfer functions
s = tf('s');
G_vco = K_vco/s;       % Control voltage to VCO phase

G = K_pd_eff*F*G_vco;
beta = 1/N;
L = G*beta;
H = feedback(G,beta);

%% Bode plot with gain and phase margins (open loop)
figure(6);
margin(L);
grid on;
title('Open-loop PLL Bode Plot and Stability Margins');

%% Root locus (open loop)
figure(7);
rlocus(L);
grid on;
title('PLL Root Locus');

%% Closed-loop Bode plot (for bandwidth)
figure(8);
bode(H);
grid on;
title('Closed-loop PLL Bode Plot');

%% Results
[GM,PM,Wcg,Wcp] = margin(L);
GM_dB = 20*log10(GM);

% Check closed-loop stability
stable = isstable(H);
if stable
    BW_rad = bandwidth(H);
    BW_Hz = BW_rad/(2*pi);
else
    BW_rad = NaN;
    BW_Hz = NaN;
end

fprintf('\n--- PLL Frequency-Domain Analysis ---\n');
fprintf('Target bandwidth       : %.2f Hz\n', w_3db/(2*pi));
fprintf('Closed-loop bandwidth  : %.2f Hz\n', BW_Hz);
fprintf('Gain margin            : %.2f dB\n', GM_dB);
fprintf('Phase margin           : %.2f degrees\n', PM);
fprintf('Gain crossover freq.   : %.2f Hz\n', Wcp/(2*pi));

if isfinite(Wcg)
    fprintf('Phase crossover freq.  : %.2f Hz\n', Wcg/(2*pi));
else
    fprintf('Phase crossover freq.  : No finite crossover\n');
end

fprintf('Closed-loop poles:\n');
disp(pole(H));

if stable
    fprintf('Closed-loop system is stable.\n');
else
    fprintf('Closed-loop system is not asymptotically stable.\n');
end

%% PLL Bandwidth Analysis

% Nominal design bandwidth
target_BW = w_3db/(2*pi);

% DC gain and -3 dB reference level
DC_gain = abs(dcgain(H));
DC_gain_dB = 20*log10(DC_gain);
BW_level_dB = DC_gain_dB - 3;

if stable

    % Frequency range for plotting (Hz)
    f = logspace(-1,4,2000);
    w = 2*pi*f;

    % Calculate closed-loop frequency response
    response = squeeze(freqresp(H,w));
    magnitude_dB = 20*log10(abs(response));

    % Create bandwidth plot
    figure(9);

    semilogx(f,magnitude_dB,'b','LineWidth',1.8);
    hold on;
    grid on;

    % Mark -3 dB bandwidth
    yline(BW_level_dB,'r--','-3 dB Level', 'LineWidth',1.3);
    xline(BW_Hz,'g--', sprintf('BW = %.2f Hz',BW_Hz), 'LineWidth',1.3);

    % Mark nominal design bandwidth
    xline(target_BW,'m:', sprintf('Design Target = %.2f Hz',target_BW), 'LineWidth',1.3);

    % Mark actual bandwidth point
    plot(BW_Hz,BW_level_dB,'ko', 'MarkerFaceColor','k','MarkerSize',7);

    xlabel('Frequency (Hz)');
    ylabel('Magnitude (dB)');
    title('PLL Closed-Loop Bandwidth Analysis');
    legend('Closed-Loop Response','-3 dB Level','Actual Bandwidth','Design Target', 'Bandwidth Point','Location','southwest');
    hold off;

else
    fprintf('\nBandwidth plot skipped: PLL is unstable.\n');
end

%% Bandwidth Information
fprintf('       PLL BANDWIDTH ANALYSIS       \n');
fprintf('Nominal Design Bandwidth : %.2f Hz\n', target_BW);
fprintf('Actual -3 dB Bandwidth   : %.2f Hz\n', BW_Hz);
fprintf('Bandwidth (rad/s)        : %.2f rad/s\n', BW_rad);
fprintf('DC Gain                  : %.4f\n', DC_gain);
fprintf('DC Gain (dB)             : %.2f dB\n', DC_gain_dB);
fprintf('-3 dB Reference Level    : %.2f dB\n', BW_level_dB);
fprintf('Gain Crossover           : %.2f Hz\n', Wcp/(2*pi));
fprintf('Phase Margin             : %.2f deg\n', PM);
if stable
    fprintf('Closed-Loop Stable       : Yes\n');
else
    fprintf('Closed-Loop Stable       : No\n');
end
