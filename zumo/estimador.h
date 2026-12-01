#ifndef ESTIMADOR_H
#define ESTIMADOR_H

#include <stdbool.h>
#include <stdint.h>
#include "route.h"

// pose del robot a 500 Hz: encoders + giroscopio, corregida con cada foto de la camara.
// La foto llega tarde (LATENCIA_S), asi que se compara contra donde creiamos
// estar en ese momento (historial) y la diferencia se le suma a la pose de ahora

void est_init(pose_t inicial, uint32_t t_us);

// ds en mm (promedio de las dos orugas), dth en rad del robot (+ izq)
void est_odometria(float ds, float dth, float hand, uint32_t t_us);

// foto de la camara que llego en t_llegada_us (el retraso lo resta el estimador)
void est_camara(pose_t cam, uint32_t t_llegada_us);

pose_t est_pose(void);

// escalas aprendidas (1.0 = la calibracion de config_rapido.h estaba bien)
float est_escala_enc(void);
float est_escala_giro(void);
float est_latencia(void);   // retraso de la camara aprendido, en s

#endif
