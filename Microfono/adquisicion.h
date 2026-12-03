// adquisicion.h - ADC a 8 kHz con DMA y dos buferes (ping-pong)
#ifndef ADQUISICION_H
#define ADQUISICION_H

#include <stdint.h>
#include <stdbool.h>

// Configura el ADC y el DMA y arranca el muestreo
void adq_iniciar(void);

// Si hay un bloque de N_BLOQUE muestras listo, lo copia a destino y devuelve true
bool adq_bloque_listo(uint16_t *destino);

// Bloques que el programa no alcanzo a leer a tiempo
uint32_t adq_bloques_perdidos(void);

#endif
