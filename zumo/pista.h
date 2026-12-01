#ifndef PISTA_H
#define PISTA_H

#include <stdbool.h>
#include <stdint.h>
#include "route.h"

// ruta para la version rapida: los mismos tramos de route.c (rectas y arcos),
// pero con pure pursuit y un perfil de velocidad calculado una sola vez al inicio

#define PERFIL_MAX 1200   // con 10 mm por muestra alcanza para 12 m de pista

typedef struct {
    ruta_t base;                 // tramos, de ruta_vuelta()
    float s_ini[MAX_SEG + 1];    // distancia acumulada al inicio de cada tramo
    float total;                 // largo de toda la vuelta
    float vmax[PERFIL_MAX];      // velocidad permitida cada ds mm
    float ds;
    int np;
    float t_estimado;            // tiempo de vuelta si siguiera el perfil exacto
    bool tocado;                 // ya paso cerca del punto final del tramo actual
    float lateral;               // ultimo error lateral, para el log
    float alfa;                  // angulo al punto de lookahead (rad), solo pure pursuit
    float e_th;                  // error de angulo contra el camino (rad), para el log
} pista_t;

void pista_armar(pista_t *p, const waypoint_t *wp, int n, int inicio, float hand);

// v = velocidad que lleva el robot (mm/s). Regresa:
//   v_obj  velocidad que pide el perfil
//   kappa  curvatura del camino un poco adelante (1/mm, + = izquierda del robot), es el feedforward
//   e_th   cuanto hay que girar para volver a la linea (rad, + = izquierda del robot)
// el giro que se pide es w = v * kappa + K_TH * e_th
ruta_estado_t pista_paso(pista_t *p, pose_t pose, float v,
                         float *v_obj, float *kappa, float *e_th);

#endif
