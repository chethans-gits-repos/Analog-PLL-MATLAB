%% ======================================================================
% Project : Analog Phase-Locked Loop (PLL) Simulation using MATLAB
% Name    : Chetan Kumar Kenche
% College : IIT Guwahati
% Date    : 29 November 2026
% File    : PLL.m
% Purpose : Core PLL simulation: phase detector, loop filter and VCO.
% =======================================================================

function [vco_out,pd_out,lf_out,phi_vco] = PLL(sig_in,fs,num,den,K_vco,K_pd,f_vco,M,N)

npts = length(sig_in);                 %Number of simulation points
T    = 1/fs;                           %Sample time
phi_vcoinitial = 2*pi*rand;            %Initialize the total phase before the PLL algorithm is started

%Initialize the VCO output before the PLL algorithm is started
vco_outinitial = sin(phi_vcoinitial);
%  vco_outinitial = square(phi_vcoinitial);

%Preallocating arrays
phi_vco = zeros(1,npts+1);             %Initialize VCO phase
vco_out = zeros(1,npts+1);             %Initialize VCO output
pd_out  = zeros(1,npts+1);             %Initialize phase detector output
lf_out  = zeros(1,npts+1);             %Initialize loop filter output

[numd,dend] = bilinear(num,den,fs);    %Transforms analog filters into their discrete equivalents
[Numd,Dend] = eqtflength(numd,dend);   %Equalize lengths of transfer function's numerator and denominator
[a,b,c,d]   = tf2ss(Numd,Dend);        %Convert transfer function loop filter parameters to state-space form

mn = size(a);
x  = zeros(mn(2),npts+1);              %Initialize state variable

%% MAIN Loop %%
for i = 1:npts
    
    %%% Phase Detector %%%

    %Initialize the start point at t = 0    
    if i == 1
        phi_vco(i) = phi_vcoinitial;
        vco_out(i) = vco_outinitial;
    end

    feedback_signal = sin(phi_vco(i)/N);

    pd_out(i) = K_pd*sig_in(i)*feedback_signal;

    %% Loop Filter %%

    %Using state-space method to calculate loop filter output
    x(:,i+1)  = a*x(:,i) + b*pd_out(i);
    lf_out(i) = c*x(:,i) + d*pd_out(i);

    %% VCO %%
    %Calculate VCO phase
    phi_vco(i+1) = phi_vco(i) + (2*pi*f_vco + K_vco*lf_out(i))*T;

    %Calculate VCO output
    vco_out(i+1) = sin(phi_vco(i+1));
    %         vco_out(i+1) = square(phi_vco(i+1));
  
end

