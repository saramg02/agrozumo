// Cosas que comparten test_radio y test_alfa: sensores, boton A,
// comandos por serial, calibracion y estadistica
#ifndef PRUEBAS_COMUN_H
#define PRUEBAS_COMUN_H

#include <stdbool.h>
#include <stdint.h>
#include "config_pruebas.h"

extern const float POS_MM[NSENS];

// sensores y boton
void pruebas_init(void);
void leer_promedio_us(float out[NSENS]);
bool boton_a_presionado(void);  // true solo en el flanco de bajada

// lee una linea del monitor serial sin bloquear
// regresa true cuando llego un enter, la linea queda en buf
bool leer_linea(char *buf, int max);

// calibracion: S3 sobre cada radio de RADIOS_CAL_MM, barra radial, S5 hacia afuera
// bloquea hasta terminar (o carga la tabla fija si USAR_CAL_FIJA)
void calibrar(void);
void imprimir_tabla(void);

// lectura en us de un sensor -> distancia de ese sensor a la esquina blanca
bool radio_sensor(int i, float lectura_us, float *r_mm);
// los 5 radios, false si alguno se sale de lo calibrado (dice cual)
bool radios_todos(const float lect[NSENS], float r[NSENS]);

// media y desviacion (muestral) de un arreglo
typedef struct {
    float media;
    float desv;
    float err_medio;     // sesgo, media - ref
    float err_abs_medio; // promedio de |est - ref|
    float rmse;
    float err_max;
} estad_t;

estad_t estadistica(const float *v, int n, float ref);
void imprimir_resumen(const char *nombre, const char *unidad,
                      const float *v, int n, float ref);

#endif
