# Analog Phase-Locked Loop (PLL) Simulation Using MATLAB

**Author:** Chetan Kumar Kenche  
**Institution:** IIT Guwahati  
**Date:** 29 November 2026

## Overview

This project models and simulates a third-order, Type-II analog phase-locked loop (PLL) in MATLAB. It uses a sinusoidal multiplier phase detector, an analog loop filter implemented through a discrete-time state-space model, and a voltage-controlled oscillator (VCO). The objective is to synchronize a free-running 1 kHz VCO to a 1.01 kHz sinusoidal reference and characterize the frequency tracking, phase locking, stability margins and closed-loop bandwidth.

The nonlinear time-domain simulation is complemented by continuous-time, small-signal frequency-domain analysis. This is a behavioral simulation, not a transistor-level circuit or hardware measurement.

## Key results

| Parameter | Result |
|---|---:|
| Reference frequency | 1010 Hz |
| Average locked VCO frequency | 1010.000 Hz |
| VCO frequency standard deviation (last 0.5 s) | 1.041 Hz |
| Nominal / measured linear-model bandwidth | 50.00 / 50.00 Hz |
| Phase margin | 54.90° |
| Gain margin | Infinite (no finite phase crossover) |
| Gain crossover frequency | 30.78 Hz |
| DC gain | 1.0000 (0 dB) |
| Closed-loop poles (rad/s) | −288.6053, −193.4266, −129.6368 |
| Linearized closed-loop stability | Stable |
| Locked phase difference (input minus feedback) | Approximately −90° |
| Mean control voltage (inferred) | Approximately 1 V |

The numerical results are from the supplied MATLAB run; phase offset is estimated from the plots and the control voltage is inferred from the VCO tuning equation. Stability margins and bandwidth describe the linearized continuous-time model, not a global nonlinear stability or capture-range guarantee.

## System architecture

```mermaid
flowchart LR
    R[Sinusoidal reference] --> PD[Multiplier phase detector]
    PD --> LF[Loop filter F of s]
    LF --> VCO[Voltage-controlled oscillator]
    VCO --> OUT[PLL output]
    VCO --> DIV[Phase division by N]
    DIV --> PD
```

The phase detector multiplies the reference and feedback sinusoids. The loop filter attenuates the high-frequency mixer component and provides the control signal for the VCO. The VCO phase is integrated sample by sample; its divided phase generates the feedback sinusoid. The demonstrated configuration uses unity feedback division, `N = 1`.

## Simulation parameters

| Parameter | Value |
|---|---:|
| Sampling frequency, $f_s$ | 44.1 kHz |
| Simulation duration | 2 s |
| Reference frequency, $f_{in}$ | 1010 Hz |
| Free-running VCO frequency, $f_0$ | 1000 Hz |
| Phase detector multiplier gain, $K_{pd}$ | 1 |
| Effective small-signal detector gain, $K_d$ | 0.5 |
| VCO gain, $K_{vco}$ | $20\pi$ rad/s/V (10 Hz/V) |
| Feedback division, $N$ | 1 |
| Target bandwidth | 50 Hz (314.16 rad/s) |
| Initial VCO phase | Uniform random phase in $[0,2\pi)$ |

## Mathematical model

### 1. Phase detector

For unit-amplitude sinusoids, the reference and feedback are

$$
r(t)=\sin(2\pi f_{in}t),\qquad b(t)=\sin(\phi_{vco}(t)/N).
$$

The implemented detector is

$$
v_{pd}(t)=K_{pd}r(t)b(t)
=\frac{K_{pd}}{2}\left[\cos(\theta_i-\theta_b)-\cos(\theta_i+\theta_b)\right].
$$

The low-frequency detector characteristic is $(K_{pd}/2)\cos(\theta_i-\theta_b)$. Near the observed equilibrium $\theta_i-\theta_b=-\pi/2$, its slope is positive and equal to $K_d=K_{pd}/2$. This explains the quadrature phase offset at lock: the VCO leads the reference by approximately 90° for the plotted case with $N=1$. The ripple at roughly twice the locked reference frequency is not completely removed by the filter.

### 2. Loop filter

$$
F(s)=\frac{1+T_2s}{T_1s(1+T_3s)}.
$$

The main script chooses the design values as follows:

$$
\begin{aligned}
\omega_{3dB}&=0.05(2\pi f_0),\\
\omega_T&=\omega_{3dB}/1.624178246,\\
\omega_2&=\omega_T/\sqrt{10},\qquad \omega_3=\omega_T\sqrt{10},\\
T_1&=\frac{K_{vco}K_d}{N\sqrt{10}\,\omega_2^2},\\
T_2&=1/\omega_2,\qquad T_3=1/\omega_3.
\end{aligned}
$$

For this configuration, $T_1\approx0.00265532$, $T_2\approx0.01634872$, and $T_3\approx0.00163487$ seconds. The filter is discretized by the bilinear transform, with sample period $T_s=1/f_s$:

$$
s=\frac{2}{T_s}\frac{1-z^{-1}}{1+z^{-1}}.
$$

The discrete transfer function is converted to a state-space realization and evaluated using

$$
x[k+1]=Ax[k]+Bv_{pd}[k],\qquad v_c[k]=Cx[k]+Dv_{pd}[k].
$$

### 3. Voltage-controlled oscillator

$$
\begin{aligned}
\phi_{vco}[k+1]&=\phi_{vco}[k]+T_s\left(2\pi f_0+K_{vco}v_c[k]\right),\\
y_{vco}[k]&=\sin(\phi_{vco}[k]),\\
f_{vco}[k]&=f_0+\frac{K_{vco}}{2\pi}v_c[k].
\end{aligned}
$$

At lock with $N=1$, the expected mean control voltage is $(1010-1000)/10=1$ V. In this ideal behavioral model no control voltage saturation is imposed.

### 4. Small-signal loop analysis

The VCO phase transfer function is $G_{vco}(s)=K_{vco}/s$. Define the forward path $G(s)=K_dF(s)G_{vco}(s)$ and feedback factor $\beta=1/N$:

$$
L(s)=\beta G(s)=\frac{K_dK_{vco}(1+T_2s)}{NT_1s^2(1+T_3s)}.
$$

$$
H(s)=\frac{G(s)}{1+\beta G(s)}=\frac{K_dK_{vco}(1+T_2s)}{T_1T_3s^3+T_1s^2+(K_dK_{vco}/N)T_2s+K_dK_{vco}/N}.
$$

The two integrators in $L(s)$ make this a Type-II PLL. The cubic closed-loop characteristic polynomial makes it third order. The −3 dB bandwidth is referenced to the DC magnitude of $H(s)$.

## Simulation results

### Frequency tracking and lock verification

![Frequency tracking, control voltage and wrapped phase difference](Results/05_Lock_Verification.png)

After an acquisition transient, the VCO tracks the 1010 Hz reference on average. The control voltage settles near 1 V with residual ripple. The wrapped input-minus-feedback phase settles close to −π/2 rad.

### Input and output comparison

![Zoomed input and PLL output waveforms](Results/04_Signal_Analysis.png)

The steady-state waveforms have the same frequency with an approximately quarter-cycle offset. This is consistent with the multiplier phase detector's quadrature equilibrium, not a failure of phase locking.

### Open-loop stability margins

![Open-loop Bode plot](Results/06_Open_Loop_Bode.png)

The linearized loop has a phase margin of 54.90° at a gain crossover of approximately 193.43 rad/s (30.78 Hz). There is no finite phase crossover, so MATLAB reports infinite gain margin for this model.

### Closed-loop bandwidth

![Closed-loop bandwidth plot](Results/09_Bandwidth_Analysis.png)

The nominal and actual −3 dB bandwidths of the linearized model agree to the displayed precision: 50.00 Hz. The reported three closed-loop poles lie in the left half-plane.

### Complete results archive

| Figure | Description |
|---|---|
| [01](Results/01_Phase_Detector.png) | Multiplier output: acquisition transient and high-frequency mixing ripple |
| [02](Results/02_Loop_Filter.png) | Control voltage: transient followed by a mean near 1 V |
| [03](Results/03_VCO_Output.png) | Full-duration VCO and reference overlay; densely plotted because of the carrier frequency |
| [04](Results/04_Signal_Analysis.png) | Zoomed input, output and divided feedback waveforms |
| [05](Results/05_Lock_Verification.png) | Frequency tracking, loop control voltage and wrapped phase difference |
| [06](Results/06_Open_Loop_Bode.png) | Open-loop Bode response and stability margins |
| [07](Results/07_Root_Locus.png) | Closed-loop pole trajectories as loop gain varies |
| [08](Results/08_Closed_Loop_Bode.png) | Linearized closed-loop magnitude and phase response |
| [09](Results/09_Bandwidth_Analysis.png) | Design target and actual −3 dB bandwidth |

[View the original MATLAB Command Window output](Results/Command_Window_Output.txt).

## Requirements and execution

- MATLAB with Signal Processing Toolbox (`bilinear`, `eqtflength`, `tf2ss`) and Control System Toolbox (`tf`, `feedback`, `margin`, `rlocus`, `bode`, `bandwidth`, etc.). A MATLAB release supporting `sgtitle`, `xline` and `yline` is required (R2018b or newer).

1. Download or clone this repository.
2. Open MATLAB and set the Current Folder to the repository root, where both `.m` files reside.
3. Open `PLLmain.m` and click **Run**, or enter the following in the Command Window:

   ```matlab
   PLLmain
   ```

4. Inspect the nine generated figures and the numerical results in the Command Window.

The VCO initial phase is randomized, so acquisition transients can vary across runs. The supplied figures and output are from one successful run. For a repeatable initial phase, a user may optionally set the MATLAB random seed with `rng(0)` before running the script.

## Repository structure

```text
Analog-PLL-MATLAB/
├── PLL.m                    # Core nonlinear PLL simulation
├── PLLmain.m                # Design, simulation and frequency-domain analysis
├── README.md                # Project documentation
├── .gitignore               # MATLAB autosave and cache exclusions
└── Results/                 # Nine original simulation plots and console output
```

## Scope and limitations

- The results demonstrate one reference-frequency offset (10 Hz) and unity feedback division. Capture range, lock range, noise tolerance and acquisition-time statistics are not characterized.
- The input is an ideal sinusoid and the VCO is an ideal behavioral model; this is not an analog IC implementation.
- `M` is retained as an unused argument in the original implementation. For `N` other than 1, the main script's VCO frequency comparison and printed target use `f_in` instead of `N*f_in`; these diagnostics would need to be updated before documenting divider configurations. The supplied `N=1` run is unaffected.
- FM modulation and demodulation are outside the scope of this repository.

## Applications

Analog PLLs are used in clock synchronization and recovery, frequency synthesis, carrier tracking, and communication receiver synchronization. This project demonstrates the underlying feedback and frequency-control principles in simulation.
