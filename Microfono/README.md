# Microfono (Pico 2W)

MAX4466 en GP26 -> ADC + DMA a 8 kHz -> filtro (FIR multibanda o banco IIR) -> Goertzel en
900 y 1200 Hz -> si el tono se confirma, manda el campo al Zumo por CAN.

Hay dos formas de usar estos archivos:

| Programa | Para que |
|---|---|
| `LocalPositioning` (demo completa) | Nucleo 0: Wi-Fi/camara -> CAN 0x100. Nucleo 1: microfono -> FIFO -> nucleo 0 -> CAN 0x200. Compila los archivos de esta carpeta. |
| `Microfono` (esta carpeta, banco de pruebas) | Solo microfono, con comandos por USB para las pruebas de PDS (sin filtro / FIR / IIR, FFT, benchmark). |

Mensaje CAN del tono (`tono_can.h`): ID `0x200`, DLC 6: campo, secuencia, magnitud x10 (uint16),
SNR en dB (int8), checksum XOR.

| Archivo | Que hace |
|---|---|
| `config.h` | Fs, tonos, orden de los filtros, umbral, ID del CAN |
| `adquisicion.c` | ADC free-running + DMA con dos buferes (igual que el Avance 1) |
| `filtros.c` | FIR multibanda (ventana Hamming) y banco IIR (Butterworth + bilineal) |
| `goertzel.c` | Energia en 900 y 1200 Hz |
| `detector.c` | Calibracion del umbral y decision (umbral, dominio 4x, 5 ventanas seguidas) |
| `tono_can.h` | Arma el mensaje CAN del tono |
| `fft.c` | FFT radix-2 para diagnostico |
| `main.c` | Banco de pruebas: comandos por USB y envio por CAN |
| `mcp2515.c` | Driver CAN con los pines de la Pico 2W (copia de LocalPositioning) |
| `ruido.py` | Genera los .wav de prueba: tono + AWGN + 2 ruidos de NoiseX-92 |

Comandos por USB del banco de pruebas: `g` imprimir, `p` pausa, `c` calibrar, `0` sin filtro,
`1` FIR, `2` IIR, `r` muestras crudas, `f` FFT despues del filtro, `t` benchmark, `k` coeficientes.
