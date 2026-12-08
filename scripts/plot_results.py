import numpy as np
import matplotlib.pyplot as plt
from scipy.fft import rfft, rfftfreq

# Cargamos o novo CSV estéreo I2S
data = np.loadtxt("i2s_capture.csv", delimiter=",", skiprows=1)
sample_idx = data[:, 0]
ref_signal = data[:, 1]
err_signal = data[:, 2]

fs = 16000
t_ms = (sample_idx / fs) * 1000.0
N = len(ref_signal)

espectro_ref = np.abs(rfft(ref_signal)) * (2.0 / N)
espectro_err = np.abs(rfft(err_signal)) * (2.0 / N)
freqs = rfftfreq(N, 1.0 / fs)

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 7))

# Gráfica 1: Dominio do tempo (Primeiros 40 ms)
mostras_40ms = int(0.04 * fs)
ax1.plot(t_ms[:mostras_40ms], ref_signal[:mostras_40ms], label="Mic Referencia (Motores)", alpha=0.8)
ax1.plot(t_ms[:mostras_40ms], err_signal[:mostras_40ms], label="Mic Erro (Cabina - tras DC Blocker)", alpha=0.8)
ax1.set_title("Sinais I2S 24-bit limpos (Dominio do Tempo)")
ax1.set_xlabel("Tempo (ms)")
ax1.set_ylabel("Amplitude normalizada")
ax1.legend()
ax1.grid(True, alpha=0.3)

# Gráfica 2: Espectro FFT
ax2.plot(freqs, espectro_ref, label="Espectro Referencia", color="#1f77b4", alpha=0.8)
ax2.plot(freqs, espectro_err, label="Espectro Erro (Sen cancelar aínda)", color="#d62728", alpha=0.8)
ax2.set_title("Espectro de Frecuencias (FFT)")
ax2.set_xlabel("Frecuencia (Hz)")
ax2.set_ylabel("Magnitude")
ax2.set_xlim(0, 800)
ax2.legend()
ax2.grid(True, alpha=0.3)

plt.tight_layout()
plt.savefig("resultado_i2s.png", dpi=150)
print("Gráfica gardada como resultado_i2s.png!")
