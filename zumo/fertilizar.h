// fertilizar.h - Campo B: fertilizacion por zonas con dosis fija o variable
#ifndef FERTILIZAR_H
#define FERTILIZAR_H

#include <stdbool.h>
#include "route.h"

typedef enum
{
    MODO_VARIABLE = 0,
    MODO_FIJA = 1
} modo_dosis_t;
typedef enum
{
    ZONA_BAJA = 0,
    ZONA_MEDIA = 1,
    ZONA_ALTA = 2
} zona_t;

#define MAX_PASADAS 12

// Arma las pasadas paralelas (waypoints con vueltas en U). Devuelve cuantos puntos.
int fert_armar_pasadas(waypoint_t *wp, int max);

// Zona y dosis objetivo segun la posicion (mapa de prescripcion)
zona_t fert_zona(float x, float y);
float fert_objetivo(zona_t z);
const char *fert_nombre_zona(zona_t z);

// Al empezar el trabajo: borra el mapa de cobertura y los totales
void fert_empezar(modo_dosis_t modo);

// Cada 0.1 s durante el trabajo: aplica la dosis donde esta el tractor,
// marca el mapa e imprime la linea FERT para el dashboard. Devuelve la dosis
// que se esta aplicando (kg/ha).
float fert_paso(float t, float x, float y, float th, float v_mms, float dt, int pasada);

// Al terminar: imprime el mapa (FERT_CELL) y el resumen (FERT_SUM)
void fert_terminar(float t);

const char *fert_nombre_modo(modo_dosis_t m);

#endif