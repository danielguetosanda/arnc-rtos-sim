# Active Rotor Noise Control (ARNC) Simulator (C++17)

A simplified software-in-the-loop (SIL) prototype of a 4-rotor active noise control (ANC) system written in C++17. It is designed to test real-time firmware architecture—block-based DMA buffering, deterministic thread scheduling, non-blocking telemetry, and ESC order-tracked Block-MEFxLMS—rather than high-fidelity aeroacoustics.

## Overview
- **Block-Based Real-Time Loop:** Processes 32-sample blocks at 16 kHz (2.0 ms block period, 4.0 ms ping-pong DMA round-trip) on a pinned `SCHED_FIFO` thread, keeping DSP execution well under a 5 ms latency budget.
- **Decoupled Telemetry:** Separates the real-time DSP thread from UDP socket I/O using a lock-free SPSC ring buffer (`LockFreeRingBuffer`) so network calls never block the audio loop.
- **Hardware Abstraction (`IAudioHardware`):** Isolates the DSP pipeline from the simulated I2S/TDM DMA and ESC telemetry source.
- **4x4 Block-MEFxLMS Controller:** Uses 128-tap adaptive FIR filters with power-of-2 circular indexing, block-level weight updates, and leakage regularization.
- **ESC Order Tracking:** Synthesizes 1st, 2nd, and 3rd blade-passing frequency (BPF) harmonics directly from simulated ESC RPM telemetry, avoiding physical reference microphones.

## Known Simplifications & Hardware Gap
This model intentionally simplifies the physical acoustics and hardware interfaces:
- **Point-Source Acoustics:** Rotors and actuators are modeled as ideal point sources with $1/r$ attenuation and propagation delay, ignoring blade-vortex interaction, airframe scattering, and turbulent wind buffeting on microphones.
- **Ideal Secondary Path $\hat{S}(z)$:** Both the plant and controller model the speaker-to-microphone path as a pure propagation delay plus scalar attenuation. Real hardware requires an offline-calibrated FIR impulse response to account for speaker phase/frequency response and amplifier dynamics.
- **Zero-Latency ESC Telemetry:** Assumes instantaneous, noise-free RPM updates. Physical flight controllers introduce DShot packet jitter and latency, requiring phase-locked tracking or RPM prediction during rapid throttle changes.

## Simulation Results
In this simplified acoustic field, tonal noise at the 1st, 2nd, and 3rd harmonics (~200, 400, and 600 Hz) is attenuated at the local error microphones (0.14 m below the rotors) and reduced at the 3 m far-field monitor points, including during a +15 Hz/s RPM ramp starting at $t = 4.0\text{ s}$. Attenuation is lower in the rotor plane due to source geometry.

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
