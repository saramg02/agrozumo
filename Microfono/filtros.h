// filtros.h - Filtro FIR multibanda y banco IIR (REQ-AUD-04, 05, 06)
#ifndef FILTROS_H
#define FILTROS_H

typedef enum {
    FILTRO_NINGUNO = 0,
    FILTRO_FIR     = 1,
    FILTRO_IIR     = 2
} filtro_t;

// Calcula los coeficientes con las formulas (se llama una vez al arrancar)
void filtros_init(void);

// Escoge el filtro activo y borra sus estados
void filtro_elegir(filtro_t f);
filtro_t filtro_actual(void);
const char *filtro_nombre(filtro_t f);

// Borra los estados (bufer circular del FIR y estados del IIR)
void filtro_reset(void);

// Filtra UNA muestra con el filtro activo
float filtro_muestra(float x);

// Para el benchmark (REQ-AUD-06)
int filtro_macs(filtro_t f);        // multiplicaciones-acumulaciones por muestra
int filtro_memoria(filtro_t f);     // bytes de coeficientes + estados

// Imprime los coeficientes (para la memoria de calculo del reporte)
void filtros_imprimir(void);

#endif
