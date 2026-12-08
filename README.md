# Active Rotor Noise Control (ARNC) — RTOS & MIMO Simulator (C++17)

A real-time Software-in-the-Loop (SIL) simulation framework for a 4-rotor Active Noise Control (ANC) system, designed with a hardware-agnostic architecture ready to be deployed on embedded RTOS targets (STM32H7, ESP32-S3, Teensy 4.1).

## What Has Been Implemented

### 1. Deterministic RTOS & Zero-Copy DMA Architecture
- **Block-Based Processing:** Operates at `16 kHz` with `BLOCK_SIZE = 32` samples (`2 ms` strict real-time deadline).
- **Zero-Copy Ping-Pong Buffering:** Simulates hardware TDM/I2S DMA Half-Transfer and Transfer-Complete interrupts using condition variables and mutexes (`0%` CPU idle wait).
- **POSIX Real-Time Scheduling:** Supports `SCHED_FIFO` thread priorities and CPU core pinning (`pthread_setaffinity_np`) to mimic dedicated microcontroller execution.

### 2. Hardware Abstraction Layer (HAL) — 24-Bit TDM Audio
- **Decoupled Interface (`IAudioHardware`):** Separates the DSP core from the underlying hardware. Porting to physical hardware only requires implementing the platform-specific I2S/TDM DMA driver.
- **24-Bit Fixed-Point Bus:** Models 10 Rx channels (4 reference mics, 4 local error mics, 2 far-field validation mics at 3m) and 4 Tx speaker channels using signed 24-bit integers packed in 32-bit words (`int32_t`), including ADC/DAC saturation clamping and 1st-order IIR DC-Blocker filters.

### 3. 3D Aeroacoustic Propagation & Global MIMO Control (MEFxLMS)
- **3D Spatial Field:** Computes exact time-of-flight delays ($\tau = d / c$), spherical attenuation ($1/r$), and directional harmonic profiles (below vs. rotor plane at 3 meters).
- **Multiple-Error Filtered-x LMS (MEFxLMS):** Runs 4 adaptive FIR filters ($L=64$) coupled through a $4 \times 4$ secondary path matrix ($S_{m,k}$) accounting for DMA round-trip latency (`64` samples) and acoustic feedback neutralization.

### 4. Live UDP Ground Station Telemetry
- Streams non-blocking binary packets over UDP (`127.0.0.1:5005`) to a Python ground station (`scripts/live_telemetry.py`) for real-time terminal level meters and spectral (FFT) before/after analysis.

## How to Build & Run

1. **Compile the C++ RTOS Simulator:**
   ```bash
   mkdir -p build && cd build
   cmake ..
   make
   cd ..
   ```

2. **Start the Python Ground Station (Terminal 1):**
   ```bash
   python3 scripts/live_telemetry.py
   ```

3. **Run the Real-Time Simulator (Terminal 2):**
   ```bash
   ./build/arnc_sim
   ```
