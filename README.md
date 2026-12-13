# Active Rotor Noise Control (ARNC) Simulator (C++17)

A simplified software-in-the-loop (SIL) prototype of a 4-rotor active noise control (ANC) system written in C++17. It explores firmware architecture (block-based DMA-style buffering, a separate telemetry thread and ESC order-tracked Block-MEFxLMS) rather than high-fidelity aeroacoustics. It runs on desktop Linux: it is **not** RTOS firmware and gives no hard real-time guarantee.

## Overview
- **Block-Based Loop:** 32-sample blocks at 16 kHz (2 ms), with 4 ms of simulated ping-pong buffering. `SCHED_FIFO` and `mlockall` are used when privileges allow. Overruns and slow blocks are counted. End-to-end latency has not been measured.
- **Telemetry Thread:** UDP and console output run outside the DSP thread, fed by a lock-free SPSC ring buffer. The simulated hardware still hands over blocks with a mutex and condition variable.
- **Hardware Abstraction (`IAudioHardware`):** Isolates the DSP pipeline from the simulated I2S/TDM DMA and ESC telemetry source.
- **4x4 Block-MEFxLMS Controller:** Uses 128-tap adaptive FIR filters with power-of-2 circular indexing, block-level weight updates, and leakage regularization.
- **ESC Order Tracking:** Synthesizes 1st, 2nd, and 3rd blade-passing frequency (BPF) harmonics directly from simulated ESC RPM telemetry, avoiding physical reference microphones.

## Known Simplifications & Hardware Gap
This model intentionally simplifies the physical acoustics and hardware interfaces:
- **Point-Source Acoustics:** Rotors and actuators are modeled as ideal point sources with $1/r$ attenuation and propagation delay, ignoring blade-vortex interaction, airframe scattering, and turbulent wind buffeting on microphones.
- **Simple Secondary Path:** The plant is a pure delay plus attenuation. The controller identifies it at startup; `--online` tries to keep updating it with a low-level probe (experimental: it does not reliably recover from path changes).
- **Zero-Latency ESC Telemetry:** Assumes instantaneous, noise-free RPM updates. Physical flight controllers introduce DShot packet jitter and latency, requiring phase-locked tracking or RPM prediction during rapid throttle changes.

## Simulation Results
In this simplified acoustic field, tonal noise at the 1st, 2nd, and 3rd harmonics (~200, 400, and 600 Hz) is attenuated at the local error microphones (0.14 m below the rotors) and reduced at the 3 m far-field monitor points, including during a +15 Hz/s RPM ramp starting at $t = 8\text{ s}$. Attenuation is lower in the rotor plane due to source geometry.

![4x4 MIMO Block-MEFxLMS Simulation Results](docs/mimo_anc_results.png)

## Build and Run
```bash
mkdir -p build && cd build
cmake ..
make -j$(nproc)
cd ..
```

Start the Python telemetry viewer in one terminal:
```bash
python3 scripts/live_telemetry.py
```

Run the simulator in another terminal (`sudo` is optional and enables `SCHED_FIFO` real-time priority):
```bash
sudo ./build/arnc_sim
```

Options: `./build/arnc_sim [hidden_delay] [--assumed] [--online] [--change N]`
