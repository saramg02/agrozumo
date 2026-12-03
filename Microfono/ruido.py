"""
ruido.py - Genera los .wav de prueba con ruido (REQ-AUD-03)

Tono (900 o 1200 Hz) + ruido blanco gaussiano (AWGN) + 2 archivos de NoiseX-92,
con la SNR que tu escojas. El .wav se reproduce con la bocina cerca del microfono.

Uso:
    python ruido.py 900 5 factory1.wav babble.wav      -> tono_900_snr5.wav
    python ruido.py 1200 -5 factory1.wav volvo.wav     -> tono_1200_snr-5.wav

Los archivos de ruido se bajan de https://github.com/speechdnn/Noises/tree/master/NoiseX-92
(deben ser .wav PCM de 16 bits). Requisitos: pip install numpy
"""
import sys
import wave
import numpy as np

FS = 8000          # igual que la Pico
DURACION = 4.0     # segundos: 1 s de solo ruido, 2 s de tono, 1 s de solo ruido


def leer_wav(nombre):
    with wave.open(nombre, "rb") as w:
        if w.getsampwidth() != 2:
            sys.exit(f"{nombre}: debe ser PCM de 16 bits")
        fs = w.getframerate()
        datos = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(float)
        if w.getnchannels() == 2:
            datos = datos.reshape(-1, 2).mean(axis=1)
    # cambiar a 8 kHz con interpolacion lineal (sin librerias de filtrado)
    t_viejo = np.arange(len(datos)) / fs
    t_nuevo = np.arange(0, t_viejo[-1], 1 / FS)
    return np.interp(t_nuevo, t_viejo, datos)


def potencia(x):
    return np.mean(x ** 2)


if __name__ == "__main__":
    if len(sys.argv) < 5:
        print(__doc__)
        sys.exit(1)
    f_tono = float(sys.argv[1])
    snr_db = float(sys.argv[2])
    n = int(DURACION * FS)
    t = np.arange(n) / FS

    # tono solo en el segundo 1 a 3
    tono = np.sin(2 * np.pi * f_tono * t) * ((t >= 1.0) & (t < 3.0))
    p_tono = 0.5  # potencia de un seno de amplitud 1

    # ruido: AWGN + los dos archivos de NoiseX-92, cada uno con la misma potencia
    rng = np.random.default_rng(0)
    awgn = rng.normal(0.0, 1.0, n)              # media cero
    ruidos = [awgn]
    for archivo in sys.argv[3:5]:
        r = leer_wav(archivo)
        r = np.resize(r, n)                     # repetir o cortar al largo del tono
        ruidos.append(r / np.sqrt(potencia(r)))
    ruido = sum(ruidos)

    # escalar el ruido para tener la SNR pedida: SNR = 10*log10(P_tono / P_ruido)
    p_ruido_deseada = p_tono / (10 ** (snr_db / 10))
    ruido = ruido * np.sqrt(p_ruido_deseada / potencia(ruido))

    y = tono + ruido
    y = y / np.max(np.abs(y)) * 0.9             # sin recortar
    salida = f"tono_{int(f_tono)}_snr{snr_db:g}.wav"
    with wave.open(salida, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(FS)
        w.writeframes((y * 32767).astype(np.int16).tobytes())
    print(f"Listo: {salida} (SNR = {snr_db} dB)")
