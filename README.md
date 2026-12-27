# FMCW Radar Digital Signal Processing (DSP) & Target Tracking

An end-to-end Frequency Modulated Continuous Wave (FMCW) radar signal processing project implemented in **MATLAB** and **Simulink**. The repository models the complete receiver signal chain from RF mixing/dechirping and IF low-pass filtering through frame-based buffering, Range-Doppler FFT processing, calibrated CA-CFAR detection, Uniform Linear Array (ULA) Angle-of-Arrival beamforming with phase calibration, Kalman filter tracking, and 16-bit Q1.15 fixed-point analysis.

---

## 📌 End-to-End RF-to-Digital Signal Chain

Modern radar and RF/satellite ground-station receivers share the same front-end to digital back-end architecture:

```
[RF FRONT-END (Analog / Dish or Array)]
  TX Chirp Synth ─► PA ─► TX Antenna ──► [Channel: Delay τ, Doppler f_d, AWGN]
                                                           │
  RX Dish / ULA ─► LNA (Preamp) ─► RF BPF ─► Mixer ◄───────┘
                                               │
[IF CONDITIONING & DIGITIZATION]               ▼
  IF Anti-Aliasing LPF ─► IF Gain ─► ADC (f_s, 16-bit Q1.15)
                                               │
[DIGITAL BACK-END (MATLAB / Simulink)]         ▼
  Frame Buffering ─► Windowing ─► Range FFT ─► Doppler FFT ─► CA-CFAR ─► ULA AoA ─► Kalman Filter
```

### Completed Modules
- **Stage 1 (Beat Signal Recovery):** Causal chirp delay ($\tau = 2R/c$), dechirping mixer, IF low-pass filtering, and FFT beat-frequency verification (`Single_Chirp.m`).
- **Stage 2 (Range-Doppler & Adaptive Detection):** Sequential Hamming-windowed Range and Doppler 1D FFTs with physical meter and m/s axes, plus square-law 1D/2D CA-CFAR with $P_{\text{fa}}$-calibrated thresholding (`Chirp_Train.m`, `CFAR_1D.m`, `CFAR_2D.m`).
- **Stage 2 (ULA Beamforming & Calibration):** 8-channel ULA with geometry-derived phase shifts ($\Delta\phi = \frac{2\pi d}{\lambda}\sin\theta$), 512-point spatial FFT angle recovery, and before/after phase-mismatch calibration (`AoA_estimation.m`, `FMCW_Reference_Model.m`).
- **Stage 2.5 (Target Tracking):** 1D (range-only) and 2D (range + Doppler velocity) constant-velocity Kalman filters (`Kalman_filter_1D.m`, `Kalman_filter_2D.m`).
- **Stage 3 (Simulink Streaming Architecture):** Modular frame-based radar model with sample-to-frame buffering and rate transitions (`FMCW_model.slx`, `buffer_test.slx`).
- **Stage 4 (Fixed-Point Analysis):** 16-bit Q1.15 fixed-point vs. 64-bit floating-point Range FFT SQNR benchmarking, saturation overflow handling, and Simulink CORDIC magnitude estimation (`fixed_point_fft.m`, `FMCW_Fixedpoint_model.slx`).

> 📊 **Verification & Architecture Summary:** See [results.md](results.md) for parameters, module-by-module verification details, and explicit scope boundaries.

---

## 📂 Repository Structure

```
Radar DSP/
├── README.md                       # Project overview & RF-to-DSP architecture
├── results.md                      # Module-by-module verification & scope summary
├── HDL_roadmap.md                  # Archived alternative FPGA/HDL roadmap
├── Matlab/                         # Algorithmic reference implementations
│   ├── Single_Chirp.m              # Causal echo, mixer + LPF, Range FFT verification
│   ├── Chirp_Train.m               # Sequential windowed 2D Range-Doppler FFT & 2D CA-CFAR
│   ├── FMCW_Reference_Model.m      # 3D sequential processing (Range -> Doppler -> AoA)
│   ├── AoA_estimation.m            # 8-channel ULA beamforming & before/after phase calibration
│   ├── CFAR_1D.m                   # 1D square-law CA-CFAR detector (Pfa-calibrated)
│   ├── CFAR_2D.m                   # 2D square-law CA-CFAR detector (Pfa-calibrated)
│   ├── Kalman_filter_1D.m          # 1D constant-velocity Kalman filter (Range only)
│   ├── Kalman_filter_2D.m          # 2D constant-velocity Kalman filter (Range + Velocity)
│   └── fixed_point_fft.m           # 16-bit Q1.15 fixed-point vs. 64-bit float FFT SQNR analysis
└── Simulink/                       # Streaming & frame-based system modeling
    ├── FMCW_model.slx              # Streaming FMCW radar baseband system
    ├── FMCW_Fixedpoint_model.slx   # 16-bit fixed-point & CORDIC magnitude model
    └── buffer_test.slx             # Frame buffering and rate transition testbench
```

---

## 🔬 Core DSP Principles

1. **FMCW Dechirping & Range Equation:** Mixing the transmitted chirp (bandwidth $B$, duration $T_c$) with the delayed echo ($\tau = 2R/c$) and low-pass filtering isolates a constant beat frequency $f_b = \frac{2BR}{cT_c}$, with range resolution $\Delta R = \frac{c}{2B}$.
2. **Sequential Range-Doppler Processing:** Fast-time FFT across samples per chirp resolves range; slow-time FFT across $N_{\text{chirps}}$ resolves Doppler velocity ($v = \frac{\lambda f_d}{2}$) from inter-chirp phase progression.
3. **Square-Law CA-CFAR Detection:** Computes local background noise power across $N_{\text{train}}$ training cells outside a guard band and sets an adaptive threshold $\alpha \cdot P_{\text{noise}}$, where $\alpha = N_{\text{train}}(P_{\text{fa}}^{-1/N_{\text{train}}} - 1)$.
4. **ULA Beamforming & Phase Calibration:** An $A$-element array spaced at $d = \lambda/2$ sees inter-element phase shift $\Delta\phi = \frac{2\pi d}{\lambda}\sin\theta$. Spatial FFT recovers $\theta$, and complex calibration weights remove channel phase offsets.
5. **Fixed-Point Quantization:** Evaluates 16-bit Q1.15 dynamic range, $1/N$ FFT scaling, saturation arithmetic, and SQNR relative to 64-bit double-precision floating-point.

---

## 🚀 Getting Started

### Prerequisites
- **MATLAB** (R2021b or newer recommended)
- **Simulink**, **Signal Processing Toolbox**, **DSP System Toolbox**, **Fixed-Point Designer** (for `fixed_point_fft.m` and `FMCW_Fixedpoint_model.slx`)

### Running the Scripts
```matlab
run('Matlab/Single_Chirp.m')           % Beat signal recovery & Range FFT verification
run('Matlab/Chirp_Train.m')            % Range-Doppler map & 2D CA-CFAR overlay
run('Matlab/AoA_estimation.m')         % 8-channel ULA beamforming & phase calibration
run('Matlab/FMCW_Reference_Model.m')   % 3D Range / Velocity / AoA estimation
run('Matlab/Kalman_filter_2D.m')       % 2D Range & Velocity Kalman filter tracking
run('Matlab/fixed_point_fft.m')        % 16-bit Q1.15 vs. 64-bit float FFT SQNR
```
Open `Simulink/FMCW_model.slx` or `Simulink/FMCW_Fixedpoint_model.slx` in MATLAB to run the streaming models.

---

## 🗺️ Status & Future Work

- [x] **Stages 1–2:** Single chirp, sequential Range-Doppler FFT, calibrated 1D/2D CA-CFAR, ULA AoA beamforming & phase calibration
- [x] **Stage 2.5:** Standalone 1D & 2D constant-velocity Kalman filters
- [x] **Stages 3–4:** Simulink frame-based streaming model & 16-bit Q1.15 fixed-point SQNR / CORDIC analysis
- [ ] **Future Work:** End-to-end CFAR-to-Kalman track management and embedded C (ARM CMSIS-DSP / QEMU) deployment

---

## 📄 License

This repository is maintained for educational and portfolio purposes.
