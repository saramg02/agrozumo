// config.h - Parametros del modulo del microfono (todo lo ajustable esta aqui)
#ifndef CONFIG_H
#define CONFIG_H

// ---------------- Adquisicion (REQ-AUD-02) ----------------
// Frecuencia de muestreo. Nyquist = FS/2 = 4000 Hz.
#define FS_HZ         8000
// Reloj del ADC = 48 MHz. Una muestra cada (1 + CLKDIV) ciclos -> 125 us exactos.
#define ADC_CLK_HZ    48000000
#define ADC_CLKDIV    ((float)(ADC_CLK_HZ / FS_HZ) - 1.0f)

// Pin del microfono MAX4466: GP26 = ADC0 (revisar que coincida con el PCB)
#define MIC_GPIO      26
#define MIC_ADC_INPUT 0

// Ventana de Goertzel: N = 240 -> 30 ms. k = f*N/FS: 900 Hz -> 27, 1200 Hz -> 36
#define N_BLOQUE      240

// Muestras crudas que se mandan con el comando 'r' (1600 = 200 ms)
#define N_CAPTURA     1600

// FFT de diagnostico (REQ-AUD-09). Potencia de 2. 2048 muestras = 256 ms.
#define N_FFT         2048

// ---------------- Tonos (REQ-AUD-01) ----------------
#define F_TONO_1      900.0     // campo 1
#define F_TONO_2      1200.0    // campo 2

// ---------------- Filtro FIR multibanda (REQ-AUD-04) ----------------
// Orden M (M+1 coeficientes). Ventana Hamming: ancho de transicion
// df = 3.3*FS/(M+1) = 3.3*8000/201 = 131 Hz. Retardo de grupo = M/(2*FS) = 12.5 ms.
#define FIR_M         200
// Medio ancho de cada banda de paso: 900 +- 75 Hz y 1200 +- 75 Hz
#define FIR_MEDIO_BW  75.0

// ---------------- Banco IIR (REQ-AUD-05) ----------------
// Un biquad pasa-banda por tono (prototipo Butterworth de orden 1).
// Medio ancho de banda de cada uno: 900 +- 50 Hz y 1200 +- 50 Hz
#define IIR_MEDIO_BW  50.0

// ---------------- Decision (REQ-AUD-08) ----------------
// Al arrancar se mide el ruido N_CALIBRACION ventanas (1.8 s).
// umbral = ruido_max * 10^(SNR_MIN_DB/20). 3.5 dB = 1.5 veces el ruido.
#define N_CALIBRACION   60
#define SNR_MIN_DB      3.5
#define UMBRAL_MIN      3.0     // piso para que el umbral nunca quede en ~0
// LocalPositioning no calibra al arrancar: usa este umbral fijo (cuentas del ADC).
// Subirlo si detecta tonos con puro ruido, bajarlo si no oye el tono.
#define UMBRAL_FIJO     10.0
// Un tono gana si su energia es al menos 4x la del otro (2x en amplitud).
// Si no, el comando es ambiguo y se rechaza.
#define DOMINIO_ENERGIA 4.0
// Se confirma tras N_CONFIRMA ventanas seguidas (5 x 30 ms = 150 ms)
#define N_CONFIRMA      5

// ---------------- Actuacion por CAN (REQ-AUD-10) ----------------
// Mensaje Pico 2W -> Zumo: ID 0x200, DLC 6 (formato en tono_can.h)
#define CAN_ID_CAMPO    0x200
#define CAMPO_DLC       6
// Despues de mandar un comando no se manda otro durante este tiempo
#define ESPERA_CMD_MS   3000

#endif
