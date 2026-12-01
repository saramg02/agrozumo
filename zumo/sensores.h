#ifndef SENSORES_H
#define SENSORES_H

#include <stdbool.h>
#include <stdint.h>

// encoders por interrupcion (x4) y giroscopio del LSM6DSO por i2c0
// devuelve true si el giroscopio respondio
bool sensores_init(void);
bool imu_ok(void);

// cuentas acumuladas, ya con el signo de config_rapido.h
int32_t enc_izq(void);
int32_t enc_der(void);

// velocidad angular en rad/s, + = gira a la izquierda. Tarda ~60 us (i2c a 1 MHz)
float giro_z(void);

// promedia el bias con el robot quieto (bloquea, solo antes de la carrera)
void giro_calibrar(int n);
// ajuste lento del bias mientras espera la camara (robot quieto)
void giro_ajustar_bias(void);
float giro_bias_dps(void);

#endif
