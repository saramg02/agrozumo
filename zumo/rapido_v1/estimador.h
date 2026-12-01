#ifndef ESTIMADOR_H
#define ESTIMADOR_H

#include <stdint.h>
#include "route.h"

// pose del robot a 500 Hz: encoders + giroscopio, corregida con cada foto de la camara.
// La foto llega tarde (LATENCIA_S), asi que se compara contra donde creiamos
// estar en ese momento (historial) y la diferencia se le suma a la pose de ahora

void est_init(pose_t inicial, uint32_t t_us);

// ds en mm (promedio de las dos orugas), dth en rad del robot (+ izq)
void est_odometria(float ds, float dth, float hand, uint32_t t_us);

// foto de la camara tomada en t_foto_us
void est_camara(pose_t cam, uint32_t t_foto_us);

pose_t est_pose(void);

#endif
