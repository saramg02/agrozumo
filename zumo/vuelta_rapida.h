// La vuelta rapida de main_rapido.c como funcion, para el campo A de zumo_mision.
// main_rapido.c (zumo_rapido) no se toca: si se cambia el lazo alla, cambiarlo aqui.
// Las constantes se comparten en config_rapido.h
#ifndef VUELTA_RAPIDA_H
#define VUELTA_RAPIDA_H

#include <pololu_zumo_2040_robot.h>

typedef enum { VR_TERMINADA, VR_PERDIDA, VR_DETENIDA } vr_resultado_t;

// al prender, con el robot quieto: encoders, giroscopio y calibracion del bias
void vuelta_rapida_init(void);

// mientras el robot esta quieto esperando: ajuste lento del bias del giroscopio
void vuelta_rapida_quieto(void);

// rumbo (rad, marco de la camara) con el que debe empezar la vuelta en P14
float vuelta_rapida_rumbo_inicial(void);

// corre una vuelta (bloquea hasta terminar). El robot debe estar quieto en P14
// y viendo al rumbo inicial. A o B la detienen. puntos = tramos completados
vr_resultado_t vuelta_rapida_correr(button *boton_a, button *boton_b, int *puntos);

#endif
