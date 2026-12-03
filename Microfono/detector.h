// detector.h - Detector de tonos: filtro + Goertzel + decision (REQ-AUD-02 a 08)
// Lo usan Microfono/main.c (pruebas DSP) y LocalPositioning (nucleo 1).
#ifndef DETECTOR_H
#define DETECTOR_H

#include <stdbool.h>

typedef struct {
    double a1, a2;      // amplitud de Goertzel en 900 y 1200 Hz
    double snr_db;      // SNR estimada del tono mas fuerte contra el ruido calibrado
    int resultado;      // 0 = ninguno, 1 = 900 Hz, 2 = 1200 Hz (ya confirmado)
    int nuevo;          // campo (1 o 2) solo en la ventana en que se confirma, si no 0
} deteccion_t;

// Goertzel, filtros (FIR por defecto) y ADC + DMA. Llamar en el nucleo que va a detectar.
void detector_init(void);

// Mide el ruido de fondo ~1.8 s y fija el umbral
void detector_calibrar(void);

// Si hay un bloque nuevo de 30 ms lo procesa, llena d y devuelve true
bool detector_bloque(deteccion_t *d);

// Reinicia el conteo de ventanas seguidas (al cambiar de filtro o recalibrar)
void detector_reiniciar(void);

// Ruido y umbral de la ultima calibracion
double detector_ruido(void);
double detector_umbral(void);

#endif
