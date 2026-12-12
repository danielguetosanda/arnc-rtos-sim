import socket
import struct
import sys
import numpy as np
import matplotlib.pyplot as plt
from scipy.fft import rfft, rfftfreq

UDP_IP = "127.0.0.1"
UDP_PORT = 5005
PACKET_FORMAT = "<IB4fI160f160f"
PACKET_SIZE = struct.calcsize(PACKET_FORMAT)

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, UDP_PORT))
sock.settimeout(None) # Wait indefinitely until the C++ simulator starts

print(f"[Telemetry] Listening for MIMO UDP packets on {UDP_IP}:{UDP_PORT}...")

times, anc_states = [], []
rms_ref, rms_err, rms_below, rms_plane, cpu_load = [], [], [], [], []
wave_below_off, wave_below_on = [], []
wave_plane_off, wave_plane_on = [], []

def draw_bar(val, max_val=0.35, width=14):
    filled = int(min(1.0, val / max_val) * width)
    return "█" * filled + "░" * (width - filled)

try:
    while True:
        data, _ = sock.recvfrom(2048)
        if len(data) != PACKET_SIZE:
            continue
        # Once the first packet arrives, use a 1.5s timeout to detect simulation end
        sock.settimeout(1.5)

        unpacked = struct.unpack(PACKET_FORMAT, data)
        block_id = unpacked[0]
        anc_on   = unpacked[1]
        r_ref, r_err, r_below, r_plane = unpacked[2:6]
        cpu_us   = unpacked[6]
        w_below  = unpacked[7:167]
        w_plane  = unpacked[167:327]

        t_sec = block_id * 0.002
        times.append(t_sec)
        anc_states.append(anc_on)
        rms_ref.append(r_ref)
        rms_err.append(r_err)
        rms_below.append(r_below)
        rms_plane.append(r_plane)
        cpu_load.append(cpu_us)

        # Collect contiguous time-domain buffers for baseline vs. active FFT comparison
        if anc_on == 0 and t_sec > 0.5:
            wave_below_off.extend(w_below)
            wave_plane_off.extend(w_plane)
        elif anc_on == 1 and t_sec > 3.5:
            wave_below_on.extend(w_below)
            wave_plane_on.extend(w_plane)

        # Live terminal readout every 4 packets (~40 ms)
        if len(times) % 4 == 0:
            status = "\033[92mANC ON \033[0m" if anc_on else "\033[91mANC OFF\033[0m"
            sys.stdout.write(
                f"\rt={t_sec:4.2f}s [{status}] | "
                f"ErrLocal: {draw_bar(r_err, 0.30, 14)} {r_err:.4f} | "
                f"FarBelow3m: {draw_bar(r_below, 0.03, 14)} {r_below:.4f} | "
                f"CPU:{cpu_us:3d}us"
            )
            sys.stdout.flush()

except socket.timeout:
    print(f"\n\n[Telemetry] Stream ended ({len(times)} packets received). Generating plots...")

if len(times) > 10:
    fig, axs = plt.subplots(3, 1, figsize=(11, 10))

    # 1. Time-domain RMS evolution
    axs[0].plot(times, rms_err, label="Local Error Mics (0.14 m)", color="#d62728", linewidth=1.5)
    axs[0].plot(times, np.array(rms_below) * 10, label="Monitor Mic 3 m Below (10x scale)", color="#1f77b4", linewidth=1.5)
    axs[0].plot(times, np.array(rms_plane) * 10, label="Monitor Mic 3 m Rotor Plane (10x scale)", color="#ff7f0e", linewidth=1.5)
    axs[0].axvline(2.0, color="green", linestyle="--", linewidth=2, label="Block-MEFxLMS Enabled (t = 2.0 s)")
    axs[0].set_title("4x4 MIMO Block-MEFxLMS Simulation: Time-Domain RMS Evolution")
    axs[0].set_xlabel("Time (s)")
    axs[0].set_ylabel("RMS Level (normalized)")
    axs[0].legend(loc="upper right")
    axs[0].grid(True, alpha=0.3)

    # 2. Spectrum at 3 m below airframe: ANC OFF vs ANC ON
    fs = 16000
    N = min(len(wave_below_off), len(wave_below_on))
    freqs = rfftfreq(N, 1.0 / fs)
    fft_b_off = np.abs(rfft(wave_below_off[:N])) * (2.0 / N)
    fft_b_on  = np.abs(rfft(wave_below_on[:N]))  * (2.0 / N)

    axs[1].plot(freqs, fft_b_off, label="3 m Below - ANC OFF", color="#7f7f7f", alpha=0.8)
    axs[1].plot(freqs, fft_b_on,  label="3 m Below - ANC ON", color="#1f77b4", linewidth=1.5)
    axs[1].set_title("Frequency Spectrum at 3 m Below Airframe (ANC OFF vs. ANC ON)")
    axs[1].set_xlabel("Frequency (Hz)")
    axs[1].set_ylabel("Magnitude")
    axs[1].set_xlim(0, 750)
    axs[1].legend()
    axs[1].grid(True, alpha=0.3)

    # 3. Spectrum at 3 m in rotor plane: ANC OFF vs ANC ON
    fft_p_off = np.abs(rfft(wave_plane_off[:N])) * (2.0 / N)
    fft_p_on  = np.abs(rfft(wave_plane_on[:N]))  * (2.0 / N)

    axs[2].plot(freqs, fft_p_off, label="3 m Rotor Plane - ANC OFF", color="#7f7f7f", alpha=0.8)
    axs[2].plot(freqs, fft_p_on,  label="3 m Rotor Plane - ANC ON", color="#ff7f0e", linewidth=1.5)
    axs[2].set_title("Frequency Spectrum at 3 m in Rotor Plane (ANC OFF vs. ANC ON)")
    axs[2].set_xlabel("Frequency (Hz)")
    axs[2].set_ylabel("Magnitude")
    axs[2].set_xlim(0, 750)
    axs[2].legend()
    axs[2].grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig("docs/mimo_anc_results.png", dpi=150)
    print("Plot saved to docs/mimo_anc_results.png")
