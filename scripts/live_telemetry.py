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
sock.settimeout(None) # Espera sen límite ata que arranques o C++!

print(f"[Ground Station] Agardando telemetría MIMO en {UDP_IP}:{UDP_PORT}...")

times, anc_states = [], []
rms_ref, rms_err, rms_below, rms_plane, cpu_load = [], [], [], [], []
wave_below_off, wave_below_on = [], []
wave_plane_off, wave_plane_on = [], []

def draw_bar(val, max_val=0.35, width=22):
    filled = int(min(1.0, val / max_val) * width)
    return "█" * filled + "░" * (width - filled)

try:
    while True:
        data, _ = sock.recvfrom(2048)
        if len(data) != PACKET_SIZE:
            continue
        # Unha vez recibido o primeiro paquete, poñemos timeout de 1.5s para detectar o fin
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

        # Gardamos ondas continuas para comparar FFT antes e despois
        if anc_on == 0 and t_sec > 0.5:
            wave_below_off.extend(w_below)
            wave_plane_off.extend(w_plane)
        elif anc_on == 1 and t_sec > 3.5: # Xa converxido
            wave_below_on.extend(w_below)
            wave_plane_on.extend(w_plane)

        # Telemetría EN VIVO na terminal cada 4 paquetes (~40 ms)
        if len(times) % 4 == 0:
            estado = "\033[92mANC ON \033[0m" if anc_on else "\033[91mANC OFF\033[0m"
            sys.stdout.write(
                f"\rt={t_sec:4.2f}s [{estado}] | "
                f"ErrLocal: {draw_bar(r_err, 0.30, 14)} {r_err:.4f} | "
                f"3mDebaixo: {draw_bar(r_below, 0.03, 14)} {r_below:.4f} | "
                f"CPU:{cpu_us:3d}us"
            )
            sys.stdout.flush()

except socket.timeout:
    print(f"\n\n[Ground Station] Voo finalizado ({len(times)} paquetes). Xerando gráficas...")

if len(times) > 10:
    fig, axs = plt.subplots(3, 1, figsize=(11, 10))

    # 1. Evolución temporal (Vese a caída en picado ao activar ANC en t=2.0s)
    axs[0].plot(times, rms_err, label="Mics Erro Locais (0.14m)", color="#d62728", linewidth=1.5)
    axs[0].plot(times, np.array(rms_below) * 10, label="Mic 3m DEBAIXO (x10 escala)", color="#1f77b4", linewidth=1.5)
    axs[0].plot(times, np.array(rms_plane) * 10, label="Mic 3m PLANO ROTOR (x10 escala)", color="#ff7f0e", linewidth=1.5)
    axs[0].axvline(2.0, color="green", linestyle="--", linewidth=2, label="Activación MEFxLMS (t=2.0s)")
    axs[0].set_title("Cancelación Global MIMO 4x4: Evolución en Tempo Real")
    axs[0].set_xlabel("Tempo (s)")
    axs[0].set_ylabel("Nivel RMS")
    axs[0].legend(loc="upper right")
    axs[0].grid(True, alpha=0.3)

    # 2. FFT a 3m DEBAIXO: ANC OFF vs ANC ON (Sen aliasing!)
    fs = 16000
    N = min(len(wave_below_off), len(wave_below_on))
    freqs = rfftfreq(N, 1.0 / fs)
    fft_b_off = np.abs(rfft(wave_below_off[:N])) * (2.0 / N)
    fft_b_on  = np.abs(rfft(wave_below_on[:N]))  * (2.0 / N)

    axs[1].plot(freqs, fft_b_off, label="3m Debaixo - ANC OFF", color="#7f7f7f", alpha=0.8)
    axs[1].plot(freqs, fft_b_on,  label="3m Debaixo - ANC ON (Cancelado!)", color="#1f77b4", linewidth=1.5)
    axs[1].set_title("Espectro a 3 metros DEBAIXO (Antes vs Despois da Cancelación Global)")
    axs[1].set_xlabel("Frecuencia (Hz)")
    axs[1].set_ylabel("Magnitude")
    axs[1].set_xlim(0, 750)
    axs[1].legend()
    axs[1].grid(True, alpha=0.3)

    # 3. FFT a 3m NO PLANO DE ROTACIÓN: ANC OFF vs ANC ON
    fft_p_off = np.abs(rfft(wave_plane_off[:N])) * (2.0 / N)
    fft_p_on  = np.abs(rfft(wave_plane_on[:N]))  * (2.0 / N)

    axs[2].plot(freqs, fft_p_off, label="3m Plano Rotor - ANC OFF", color="#7f7f7f", alpha=0.8)
    axs[2].plot(freqs, fft_p_on,  label="3m Plano Rotor - ANC ON (Cancelado!)", color="#ff7f0e", linewidth=1.5)
    axs[2].set_title("Espectro a 3 metros NO PLANO DE ROTACIÓN (Antes vs Despois)")
    axs[2].set_xlabel("Frecuencia (Hz)")
    axs[2].set_ylabel("Magnitude")
    axs[2].set_xlim(0, 750)
    axs[2].legend()
    axs[2].grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig("build/cancelacion_global_mimo.png", dpi=150)
    print("Gráfica gardada en build/cancelacion_global_mimo.png!")
