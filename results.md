# FMCW Radar Signal Processing & Tracking — Verification & Architecture Summary

---

## 1. Executive Summary

This document summarizes the architecture, implemented modules, and verified simulation behavior of the **FMCW Radar Signal Processing & Tracking** project in **MATLAB** and **Simulink**.

The project models the end-to-end signal flow from **RF mixing and IF conditioning** through **digital baseband signal processing**, **array beamforming**, **target tracking**, and **16-bit fixed-point quantization analysis** — demonstrating core RF-to-DSP system engineering principles applicable to radar, sonar, and satellite RF/ground-station receiver back-ends.

---

## 2. End-to-End RF-to-Digital Receiver Signal Chain

```
[RF FRONT-END (Analog / Dish or Array)]
  TX Chirp Synth ─► PA ─► TX Antenna ──► [Channel: Round-Trip Delay τ, Doppler f_d, AWGN]
                                                                    │
  RX Dish / ULA ─► LNA (Preamp) ─► RF BPF ─► Mixer (× TX Ref) ◄─────┘
                                                    │
[IF CONDITIONING & DIGITIZATION]                    ▼
  IF Anti-Aliasing LPF ─► IF Gain ─► ADC (f_s, 16-bit Q1.15 Quantization)
                                                    │
[DIGITAL BACK-END (MATLAB / Simulink)]              ▼
  Frame Buffering ─► Hamming Window ─► Range FFT ─► Doppler FFT ─► CA-CFAR ─► ULA AoA ─► Kalman Tracker
```

- **Simulated in MATLAB & Simulink:** Linear chirp generation, causal round-trip delay ($\tau = 2R/c$), inter-chirp Doppler phase progression, AWGN, dechirping mixer, IF low-pass filtering, frame buffering, 16-bit Q1.15 fixed-point FFT quantization, sequential Range-Doppler FFT, 1D/2D CA-CFAR detection, ULA spatial beamforming with phase calibration, and 1D/2D constant-velocity Kalman filtering.
- **Architectural / Out of Scope in This Version:** Physical dish radiation patterns, RF LNA noise figure cascade, hardware ADC/DMA drivers, and real-time embedded target deployment (deferred to future work).

---

## 3. Simulation Parameters (MATLAB Reference Baseline)

| Parameter | Symbol | Value | Unit | Reference Script(s) |
| :--- | :---: | :---: | :---: | :--- |
| **ADC Sampling Rate** | $f_s$ | $1000$ ($2000$ in fixed-point FFT) | $\text{Hz}$ | All MATLAB scripts |
| **Chirp Duration** | $T_c$ | $1.0$ | $\text{s}$ | `Single_Chirp.m`, `Chirp_Train.m`, `FMCW_Reference_Model.m` |
| **Sweep Band** | $f_1 \to f_2$ | $50 \to 150$ | $\text{Hz}$ | `Single_Chirp.m`, `Chirp_Train.m`, `AoA_estimation.m`, `FMCW_Reference_Model.m` |
| **Bandwidth** | $B$ | $100$ | $\text{Hz}$ | Derived ($f_2 - f_1$) |
| **Propagation Speed** | $c$ | $1500$ | $\text{m/s}$ | Acoustic-scaled baseband simulation benchmark |
| **Range Resolution** | $\Delta R = c / (2B)$ | $7.5$ | $\text{m}$ | Derived |
| **Effective Doppler Carrier** | $f_c$ | $1000$ | $\text{Hz}$ | `Chirp_Train.m`, `FMCW_Reference_Model.m` ($\lambda = 1.5\text{ m}$) |
| **Slow-Time Chirps** | $N_{\text{chirps}}$ | $64$ / $128$ | — | `FMCW_Reference_Model.m` / `Chirp_Train.m` |
| **ULA Elements** | $A$ | $8$ ($d = \lambda/2$) | — | `AoA_estimation.m`, `FMCW_Reference_Model.m` |
| **Fixed-Point Format** | Q1.15 | Signed 16-bit, 15 frac bits | — | `fixed_point_fft.m`, `FMCW_Fixedpoint_model.slx` |

---

## 4. Module-by-Module Verification

### 4.1 Single-Chirp Dechirping & Range Recovery ([`Single_Chirp.m`](Matlab/Single_Chirp.m))
- **Implementation:** Generates a linear chirp $x(t)$, simulates a causal delayed reflection $y(t) = x(t - \tau)$ with $y(t < \tau) = 0$ for $R_{\text{true}} = 150\text{ m}$ ($\tau = 0.2\text{ s}$), mixes $x \cdot y$, applies an IF low-pass filter (`cutoff = B`), and computes a Hamming-windowed Range FFT.
- **Verification:** Script prints expected vs. measured beat frequency ($f_b = \frac{2BR}{cT_c} = 20.0\text{ Hz}$) and recovers $R_{\text{est}} = 150.0\text{ m}$.

### 4.2 2D Range-Doppler Processing & CA-CFAR ([`Chirp_Train.m`](Matlab/Chirp_Train.m), [`CFAR_1D.m`](Matlab/CFAR_1D.m), [`CFAR_2D.m`](Matlab/CFAR_2D.m))
- **Implementation:**
  - Models a moving target ($R_0 = 150\text{ m}$, $v = 0.05\text{ m/s}$, keeping total CPI displacement within one range bin to avoid range cell migration) with AWGN and IF low-pass filtering.
  - Applies Hamming windowing on both fast-time and slow-time axes, followed by **sequential 1D FFTs** (Range FFT along columns, positive baseband frequencies extracted, then centered Doppler FFT along rows).
  - Runs square-law power (`abs(signal).^2`) **2D CA-CFAR** with $T = 4$ training cells, $G = 2$ guard cells ($N_{\text{train}} = 144$), and calibrated threshold multiplier:
    $$\alpha = N_{\text{train}} \left( P_{\text{fa}}^{-1/N_{\text{train}}} - 1 \right), \quad P_{\text{fa}} = 10^{-6}$$
- **Verification:** Overlaid CFAR detections align with the physical Range-Doppler peak at $R \approx 150\text{ m}$ and $|v| \approx 0.05\text{ m/s}$ on calibrated meter and m/s axes.
- **Known Architectural Notes:** Because the mixer output is real-valued (`cos`) rather than complex I/Q, Doppler energy appears symmetrically at $\pm v$; adjacent main-lobe cells around strong peaks also trigger CFAR (in production systems, non-maximum suppression / peak clustering follows CFAR).

### 4.3 Multi-Channel ULA Beamforming & Phase Calibration ([`AoA_estimation.m`](Matlab/AoA_estimation.m), [`FMCW_Reference_Model.m`](Matlab/FMCW_Reference_Model.m))
- **Implementation:**
  - Simulates an 8-element Uniform Linear Array ($d = \lambda/2$) with geometry-derived inter-element phase shifts $\Delta\phi = \frac{2\pi d}{\lambda}\sin\theta$.
  - Isolates the target range bin via fast-time Range FFT, extracts the complex spatial snapshot across the 8 channels, and estimates azimuth via a 512-point zero-padded spatial FFT beamformer.
  - **Calibration Demonstration (`AoA_estimation.m`):** Injects a $+105^\circ$ phase mismatch on channel 3, plots the degraded uncalibrated beam pattern, applies complex phase calibration weights ($e^{-j\phi_{\text{err}}}$), and overlays the restored beam pattern against the true AoA.
  - **3D Reference Model (`FMCW_Reference_Model.m`):** Chains sequential Range FFT $\to$ Doppler FFT $\to$ Spatial FFT and prints true vs. estimated **Range (m)**, **|Velocity| (m/s)**, and **AoA (deg)**.

### 4.4 Target Tracking — 1D & 2D Kalman Filters ([`Kalman_filter_1D.m`](Matlab/Kalman_filter_1D.m), [`Kalman_filter_2D.m`](Matlab/Kalman_filter_2D.m))
- **Implementation:** Implements constant-velocity state-space Kalman filters ($\Delta t = 0.1\text{ s}$, 50 frames) comparing:
  - **1D observation ($H = [1\ 0]$):** Measures noisy range only ($\sigma_R = 2\text{ m}$) and infers velocity through the motion model.
  - **2D observation ($H = I_2$):** Incorporates direct noisy Doppler velocity ($\sigma_v = 0.5\text{ m/s}$) alongside range for faster velocity convergence and smoother state estimates.
- **Scope Note:** Both scripts are standalone tracker benchmarks using synthetic Gaussian measurements; multi-target data association (nearest-neighbor gating / track initiation-deletion) and direct CFAR-to-Kalman chaining are not implemented in this version.

### 4.5 Simulink Frame-Based Streaming Architecture ([`FMCW_model.slx`](Simulink/FMCW_model.slx), [`buffer_test.slx`](Simulink/buffer_test.slx))
- **Implementation:** Translates batch MATLAB operations into a streaming, frame-based Simulink model organized into modular subsystems (`FMCW_Transmitter`, `Target_Channel`, `Rx_Mixer`, `Range_DSP`) with sample-to-frame buffering ($N = 1024$), Hamming windowing, streaming FFT, and rate transitions.

### 4.6 16-Bit Fixed-Point Quantization Analysis ([`fixed_point_fft.m`](Matlab/fixed_point_fft.m), [`FMCW_Fixedpoint_model.slx`](Simulink/FMCW_Fixedpoint_model.slx))
- **Implementation:** Benchmarks a 1024-point Hamming-windowed Range FFT ($f_s = 2000\text{ Hz}$, $f_b = 50\text{ Hz}$, input $\text{SNR} = 25\text{ dB}$, `rng(42)`) in **64-bit IEEE double** vs. **16-bit signed Q1.15 fixed-point** (`fi(..., 1, 16, 15)` with $1/N$ scaling and saturation).
- **Verified Metrics (`fixed_point_fft.m`):**
  - Computes empirical **SQNR** directly via $10\log_{10}(\sum |X_{\text{float}}|^2 / \sum |X_{\text{recon}} - X_{\text{float}}|^2)$ (~$59\text{ dB}$).
  - Preserves the beat-frequency peak bin with zero frequency shift relative to the 64-bit floating-point reference.
- **Simulink Fixed-Point Model (`FMCW_Fixedpoint_model.slx`):** Applies fixed-point scaling, saturation overflow handling, and CORDIC vector magnitude estimation in place of floating-point $\sqrt{I^2 + Q^2}$.

---

## 5. Status & Future Extensions

| Component | Status | Primary Artifact(s) |
| :--- | :---: | :--- |
| RF-to-DSP Signal Chain & Single-Chirp Range Recovery | Implemented | `Matlab/Single_Chirp.m` |
| 2D Range-Doppler Processing & Calibrated CA-CFAR | Implemented | `Matlab/Chirp_Train.m`, `Matlab/CFAR_1D.m`, `Matlab/CFAR_2D.m` |
| 8-Channel ULA Beamforming & Phase Calibration | Implemented | `Matlab/AoA_estimation.m`, `Matlab/FMCW_Reference_Model.m` |
| 1D & 2D Constant-Velocity Kalman Filtering | Implemented | `Matlab/Kalman_filter_1D.m`, `Matlab/Kalman_filter_2D.m` |
| Simulink Streaming & 16-Bit Fixed-Point Modeling | Implemented | `Simulink/FMCW_model.slx`, `Simulink/FMCW_Fixedpoint_model.slx`, `Matlab/fixed_point_fft.m` |
| End-to-End CFAR-to-Kalman Integration & Embedded C (ARM/QEMU) | Deferred | Planned next phase |
