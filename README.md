# ARNC RTOS Simulator (C++17)

Software-in-the-Loop (SIL) simulator for a real-time Active Rotor Noise Control (ARNC) system.

## Architecture
- **Deterministic RTOS & DMA:** Block-based processing (`BLOCK_SIZE = 32` @ 16 kHz = 2 ms latency) using a zero-copy circular Ping-Pong buffer.
- **Hardware Abstraction Layer (HAL):** Decoupled 24-bit stereo I2S interface (`int32_t`), ready to be ported to bare-metal/RTOS targets (STM32, ESP32-S3, Teensy 4.1).
- **DSP Pipeline:** 24-bit fixed-to-floating point conversion, 1st-order IIR DC-Blocker filter, and ADC/DAC saturation (clamping) protection.
