// main.c - Banco de pruebas DSP del microfono (Pico 2W)
//
// Sirve para las pruebas del modulo de PDS: comparar sin filtro / FIR / IIR,
// FFT antes y despues, benchmark y coeficientes. Tambien manda el campo por CAN.
// (En la demo completa la deteccion corre en el nucleo 1 de LocalPositioning.)
//
// Comandos por USB (una letra):
//   g -> imprimir deteccion (por defecto): "G,ms,A900,A1200,resultado,snr_db,filtro"
//   p -> pausa (deja de imprimir, pero sigue detectando y mandando por CAN)
//   c -> recalibrar el umbral (dejar solo el ruido de fondo ~2 s)
//   0 -> sin filtro   1 -> filtro FIR   2 -> banco IIR   (recalibra solo)
//   r -> manda N_CAPTURA muestras crudas a la PC
//   f -> FFT de la senal DESPUES del filtro activo (con 0 = senal cruda)
//   t -> benchmark: us por muestra, MAC y % de CPU de cada filtro
//   k -> imprime los coeficientes de los filtros y la estabilidad del IIR
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "pico/stdlib.h"
#include "config.h"
#include "adquisicion.h"
#include "detector.h"
#include "fft.h"
#include "filtros.h"
#include "mcp2515.h"
#include "tono_can.h"

static uint16_t bloque[N_BLOQUE];
static uint8_t secuencia = 0;

// ---------------- CAN ----------------

static void mandar_campo(int campo, double magnitud, double snr_db) {
    can_frame_t f = tono_a_frame(campo, secuencia++, magnitud, snr_db);
    bool ok = mcp2515_send_message(&f);
    printf("CMD field=%d seq=%u mag=%.1f snr=%.1f dB -> CAN TX %s\n",
           campo, f.data[1], magnitud, snr_db, ok ? "OK" : "FAILED");
}

// ---------------- Diagnostico ----------------

static uint16_t captura[N_FFT];     // N_FFT >= N_CAPTURA, sirve para 'r' y 'f'
static float fft_re[N_FFT], fft_im[N_FFT];

// Junta n muestras seguidas. Devuelve true si no se perdio ningun bloque.
static bool capturar(int n) {
    uint32_t perdidos0 = adq_bloques_perdidos();
    int llenas = 0;
    while (llenas < n) {
        if (adq_bloque_listo(bloque)) {
            for (int i = 0; i < N_BLOQUE && llenas < n; i++)
                captura[llenas++] = bloque[i];
        }
    }
    return adq_bloques_perdidos() == perdidos0;
}

// 'r': muestras crudas
static void enviar_crudo(void) {
    bool continuas = capturar(N_CAPTURA);
    printf("RAW_BEGIN %d %d %d\n", FS_HZ, N_CAPTURA, continuas ? 1 : 0);
    for (int i = 0; i < N_CAPTURA; i++) printf("%u\n", captura[i]);
    printf("RAW_END\n");
}

// 'f': FFT de la senal despues del filtro activo (antes vs despues, REQ-AUD-09)
static void enviar_fft(void) {
    bool continuas = capturar(N_FFT);
    float media = 0;
    for (int i = 0; i < N_FFT; i++) media += captura[i];
    media /= N_FFT;

    filtro_reset();
    for (int i = 0; i < N_FFT; i++) {
        float s = ((float)captura[i] - media) / 2048.0f;   // normalizado a +-1
        fft_re[i] = filtro_muestra(s);
        fft_im[i] = 0.0f;
    }
    filtro_reset();

    ventana_hann(fft_re, N_FFT);
    fft_radix2(fft_re, fft_im, N_FFT);

    printf("FFT_BEGIN %d %d %d %s\n", FS_HZ, N_FFT, continuas ? 1 : 0,
           filtro_nombre(filtro_actual()));
    for (int k = 0; k <= N_FFT / 2; k++) {
        float mag = sqrtf(fft_re[k] * fft_re[k] + fft_im[k] * fft_im[k]);
        mag = mag * 2.0f / N_FFT * 2.0f;     // un lado y perdida de la ventana
        float db = 20.0f * log10f(mag + 1e-9f);
        printf("%.2f,%.2f\n", (double)((float)k * FS_HZ / N_FFT), (double)db);
    }
    printf("FFT_END\n");
}

// 't': tiempo de cada filtro con 1 s de senal (8000 muestras), REQ-AUD-06
static void benchmark(void) {
    filtro_t antes = filtro_actual();
    const filtro_t lista[3] = { FILTRO_NINGUNO, FILTRO_FIR, FILTRO_IIR };
    volatile float salida = 0;
    for (int j = 0; j < 3; j++) {
        filtro_elegir(lista[j]);
        uint64_t t0 = time_us_64();
        for (int i = 0; i < FS_HZ; i++)
            salida += filtro_muestra(100.0f * sinf(0.7f * i));
        uint64_t t1 = time_us_64();
        // NONE mide solo el costo de generar el seno; restarlo a FIR e IIR
        double us = (double)(t1 - t0) / FS_HZ;
        printf("BENCH %s: %.3f us/sample (incl. sine), MAC/sample=%d, memory=%d B, CPU=%.2f %% of Ts=125 us\n",
               filtro_nombre(lista[j]), us, filtro_macs(lista[j]),
               filtro_memoria(lista[j]), us / (1e6 / FS_HZ) * 100.0);
    }
    (void)salida;
    filtro_elegir(antes);
    printf("Subtract the NONE time from FIR and IIR to get the filter cost only.\n");
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);     // tiempo para que la PC reconozca el puerto USB

    // ---- CAN ----
    mcp2515_init();
    if (!mcp2515_set_bitrate_500kbps_8mhz()) printf("MCP2515 bitrate config failed\n");
    if (!mcp2515_set_mode(MCP2515_MODE_NORMAL)) printf("MCP2515 failed to enter NORMAL mode\n");

    // ---- DSP ----
    detector_init();
    printf("Microphone test bench: %.0f Hz -> field 1, %.0f Hz -> field 2\n", F_TONO_1, F_TONO_2);
    printf("Commands: g p c 0 1 2 r f t k\n");
    filtros_imprimir();
    detector_calibrar();

    bool imprimir = true;
    uint32_t cuenta = 0;
    absolute_time_t libre_desde = get_absolute_time();  // cuando se puede mandar otro
    deteccion_t d;

    while (true) {
        int c = getchar_timeout_us(0);
        if (c == 'g') imprimir = true;
        else if (c == 'p') imprimir = false;
        else if (c == 'c') detector_calibrar();
        else if (c == '0') { filtro_elegir(FILTRO_NINGUNO); detector_calibrar(); }
        else if (c == '1') { filtro_elegir(FILTRO_FIR);     detector_calibrar(); }
        else if (c == '2') { filtro_elegir(FILTRO_IIR);     detector_calibrar(); }
        else if (c == 'r') enviar_crudo();
        else if (c == 'f') enviar_fft();
        else if (c == 't') benchmark();
        else if (c == 'k') filtros_imprimir();

        if (!detector_bloque(&d)) continue;

        // actuacion: se manda el campo UNA vez y luego se espera ESPERA_CMD_MS
        if (d.nuevo != 0 && time_reached(libre_desde)) {
            mandar_campo(d.nuevo, d.nuevo == 1 ? d.a1 : d.a2, d.snr_db);
            libre_desde = make_timeout_time_ms(ESPERA_CMD_MS);
        }

        // 1 de cada 3 ventanas (~11 lineas/s) para que se pueda leer
        if (imprimir && (cuenta++ % 3) == 0) {
            const char *res = d.resultado == 1 ? "900HZ" : d.resultado == 2 ? "1200HZ" : "NONE";
            printf("G,%lu,%.1f,%.1f,%s,%.1f,%s\n",
                   (unsigned long)to_ms_since_boot(get_absolute_time()),
                   d.a1, d.a2, res, d.snr_db, filtro_nombre(filtro_actual()));
        }
    }
}
