// Config de las pruebas 1 (radio) y 2 (angulo alfa) en la zona de grises
#ifndef CONFIG_PRUEBAS_H
#define CONFIG_PRUEBAS_H

#include "alpha_math.h"  // NSENS = 5

// posicion de cada sensor respecto al central (mm), S1 (izq) a S5 (der)
// MEDIR con regla en el zumo, son los mismos del alpha_angle.c de la parte E
#define POS_SENSORES_MM { -30.0f, -15.0f, 0.0f, 15.0f, 30.0f }

// distancias de S3 a la esquina blanca donde se calibra
// tienen que cubrir los radios que se van a probar, si no sale "out of range"
#define N_CAL 5
// los puntos del principio donde todavia no cambia el gris se brincan solos
#define RADIOS_CAL_MM { 20.0f, 60.0f, 90.0f, 120.0f, 140.0f }

// cada muestra es el promedio de varias lecturas para bajar el ruido
#define LECTURAS_POR_MUESTRA 10
#define PAUSA_LECTURA_MS     2

// cuantas muestras se toman por medicion para sacar media y desviacion
#define N_REPETICIONES 20
#define PAUSA_MUESTRA_MS 50

// referencia por default, se puede cambiar por el monitor serial
// (r <mm> en la prueba 1, a <grados> en la prueba 2)
#define RADIO_REF_MM   100.0f
#define ALFA_REF_DEG   30.0f

// 1 = usa la tabla de abajo y se salta la calibracion al arrancar
// la tabla sale impresa ya lista para pegar despues de calibrar
#define USAR_CAL_FIJA 0
#define CAL_FIJA_US { \
    { 0, 0, 0, 0, 0 }, \
    { 0, 0, 0, 0, 0 }, \
    { 0, 0, 0, 0, 0 }, \
    { 0, 0, 0, 0, 0 }, \
    { 0, 0, 0, 0, 0 }, \
}

#endif
