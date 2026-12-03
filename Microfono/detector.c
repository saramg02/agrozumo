// detector.c - Por cada bloque de 30 ms: quitar DC -> filtro -> Goertzel -> decision
#include "detector.h"
#include "config.h"
#include "adquisicion.h"
#include "goertzel.h"
#include "filtros.h"
#include <stdio.h>
#include <stdint.h>
#include <math.h>

static uint16_t bloque[N_BLOQUE];
static double x[N_BLOQUE];
static goertzel_t g1, g2;
// valores si no se llama detector_calibrar(); umbral = 1.5 x ruido (3.5 dB)
static double ruido = UMBRAL_FIJO / 1.5;
static double umbral = UMBRAL_FIJO;
static int candidato_prev = 0;
static int consecutivas = 0;

// Quita el offset de DC (~2048) y pasa cada muestra por el filtro activo
static void preparar_bloque(void) {
    double media = 0;
    for (int i = 0; i < N_BLOQUE; i++) media += bloque[i];
    media /= N_BLOQUE;
    for (int i = 0; i < N_BLOQUE; i++)
        x[i] = filtro_muestra((float)(bloque[i] - media));
}

void detector_init(void) {
    goertzel_init(&g1, F_TONO_1, FS_HZ);
    goertzel_init(&g2, F_TONO_2, FS_HZ);
    filtros_init();
    filtro_elegir(FILTRO_FIR);
    adq_iniciar();
}

void detector_calibrar(void) {
    printf("Calibrating %.1f s with filter %s: only background noise please...\n",
           N_CALIBRACION * (double)N_BLOQUE / FS_HZ, filtro_nombre(filtro_actual()));
    // los primeros bloques se tiran para que pase el transitorio del filtro
    int n = -3;
    double maximo = 0;
    while (n < N_CALIBRACION) {
        if (adq_bloque_listo(bloque)) {
            preparar_bloque();
            if (n >= 0) {
                double a1 = goertzel_amplitud(&g1, x, N_BLOQUE);
                double a2 = goertzel_amplitud(&g2, x, N_BLOQUE);
                if (a1 > maximo) maximo = a1;
                if (a2 > maximo) maximo = a2;
            }
            n++;
        }
    }
    ruido = maximo > 0.01 ? maximo : 0.01;
    umbral = ruido * pow(10.0, SNR_MIN_DB / 20.0);
    if (umbral < UMBRAL_MIN) umbral = UMBRAL_MIN;
    detector_reiniciar();
    printf("CAL filter=%s noise_max=%.2f threshold=%.2f\n",
           filtro_nombre(filtro_actual()), ruido, umbral);
}

void detector_reiniciar(void) {
    candidato_prev = 0;
    consecutivas = 0;
}

double detector_ruido(void)  { return ruido; }
double detector_umbral(void) { return umbral; }

bool detector_bloque(deteccion_t *d) {
    if (!adq_bloque_listo(bloque)) return false;

    // 1) filtrar  2) Goertzel en los dos tonos
    preparar_bloque();
    double p1 = goertzel_potencia(&g1, x, N_BLOQUE);
    double p2 = goertzel_potencia(&g2, x, N_BLOQUE);
    d->a1 = goertzel_amplitud(&g1, x, N_BLOQUE);
    d->a2 = goertzel_amplitud(&g2, x, N_BLOQUE);

    double a_max = d->a1 > d->a2 ? d->a1 : d->a2;
    d->snr_db = 20.0 * log10(a_max / ruido + 1e-9);

    // 3) ventana valida: pasa el umbral y domina 4x en energia al otro tono
    //    (si los dos son parecidos es ambiguo y no cuenta)
    int candidato = 0;
    if (d->a1 > umbral && p1 >= DOMINIO_ENERGIA * p2) candidato = 1;
    else if (d->a2 > umbral && p2 >= DOMINIO_ENERGIA * p1) candidato = 2;

    // 4) se confirma tras N_CONFIRMA ventanas seguidas con el mismo tono
    if (candidato != 0 && candidato == candidato_prev) consecutivas++;
    else consecutivas = (candidato != 0) ? 1 : 0;
    candidato_prev = candidato;

    d->resultado = consecutivas >= N_CONFIRMA ? candidato : 0;
    d->nuevo = consecutivas == N_CONFIRMA ? candidato : 0;
    return true;
}
