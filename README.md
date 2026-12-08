# Active Rotor Noise Control (ARNC) Simulator (C++17)

A simple software-in-the-loop simulation of active noise control for a 4-rotor drone. It uses a simplified acoustic model (propagation delay, 1/r attenuation and harmonic directivity) and has not been tested on hardware.

## What it includes
- Block processing at 16 kHz with 32-sample blocks (2 ms), using a simulated ping-pong DMA.
- A hardware interface (`IAudioHardware`) that separates the DSP code from audio I/O.
- A 4x4 Block-MEFxLMS controller with 128-tap filters and circular buffers.
- A synthetic multi-harmonic reference generated from simulated rotor RPM.
- UDP telemetry to a Python script for level meters and FFT plots.

## Results
In simulation, noise at the harmonics near 200, 400 and 600 Hz is reduced but not removed, both below the drone and in the rotor plane at 3 m. The reduction is smaller in the rotor plane.

## Build and run
```bash
mkdir -p build && cd build
cmake ..
make
cd ..
```

Start the telemetry script in one terminal:
```bash
python3 scripts/live_telemetry.py
```

Run the simulator in another:
```bash
./build/arnc_sim
```
