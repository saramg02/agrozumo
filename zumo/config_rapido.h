#ifndef CONFIG_RAPIDO_H
#define CONFIG_RAPIDO_H

// constantes de la version rapida (zumo_rapido). Lo de config.h se sigue usando
// (MMS_POR_UNIDAD, ANCHO_ORUGAS_MM, V_MAX_RUEDA, LATENCIA_S, RADIO_WP_MM, etc)
#include "config.h"

// ---- lazo de control ----
#define DT_US            2000     // 500 Hz, sin sleep, se espera con time_us_64
#define LOG_CADA         50       // guarda una linea TRAJ cada 50 ciclos (10 Hz)
#define LOG_N            400      // 40 s de log en RAM, se imprime al terminar

// ---- encoders (pines del zumo 2040, A y B) ----
// para revisarlos: antes de arrancar imprime enc=izq,der en mm. Empujar el robot
// hacia adelante con la mano, los dos deben subir. Si uno baja, cambiar su signo
#define ENC_IZQ_A        12
#define ENC_IZQ_B        13
#define ENC_DER_A        8
#define ENC_DER_B        9
#define ENC_SIGNO_IZQ    1
#define ENC_SIGNO_DER    1
#define RELACION_MOTOR   75.81f   // 50:1 -> 51.45, 75:1 -> 75.81, 100:1 -> 100.37
#define DIAM_RUEDA_MM    39.0f    // calibrar: empujarlo 500 mm y ver que diga 500
#define MM_POR_CUENTA    (3.14159265f * DIAM_RUEDA_MM / (12.0f * RELACION_MOTOR))

// ---- giroscopio LSM6DSO / LSM6DSOX (i2c0) ----
// girarlo a mano a la izquierda (antihorario visto desde arriba): gz debe salir +
#define IMU_SDA          4
#define IMU_SCL          5
#define IMU_ADDR         0x6B
#define GIRO_SIGNO       1.0f
#define CALIB_GIRO_N     800      // muestras al prender para sacar el bias (robot quieto)

// ---- perfil de velocidad (mm/s, mm/s^2) ----
#define V_RECTA          520.0f   // tope en recta
#define A_LAT            1500.0f  // aceleracion lateral max en curva, v = sqrt(A_LAT * radio)
#define A_ACEL           1600.0f  // que tan duro sale de la curva
#define A_FRENO          1100.0f  // con cuanto frena antes de la curva
#define V_ARRANQUE       120.0f
#define V_FINAL          220.0f   // llega a P14 con esto, no frena hasta V_MIN
#define T_ANTICIPO_S     0.06f    // ve el perfil un poco adelante por el retraso de los motores
#define PERFIL_DS_MM     10.0f

// ---- seguidor de linea ----
// 1 = stanley (angulo del camino + correccion lateral + curvatura adelantada)
// 0 = pure pursuit, el de la primera version
#define CONTROL_STANLEY  1

// stanley: w = v * curvatura + K_TH * (angulo del camino - atan(K_LAT_ST * e / (v + V_SUAVE_ST)) - angulo)
#define K_TH             9.0f     // 1/s, que tan rapido endereza el angulo. Si cabecea bajarlo
#define K_LAT_ST         4.0f     // 1/s, que tan rapido regresa a la linea. Si zigzaguea bajarlo
#define V_SUAVE_ST       60.0f    // mm/s, evita que a baja velocidad la correccion sea enorme
#define T_FF_S           0.07f    // anticipa la curva que viene (retraso de motores)

// pure pursuit (solo si CONTROL_STANLEY es 0)
#define LOOK_MIN_MM      55.0f    // mas chico = sigue mas pegado pero zigzaguea
#define LOOK_K_S         0.16f    // lookahead = LOOK_MIN + LOOK_K * v
#define LOOK_MAX_MM      150.0f

// ---- lazo de giro con el giroscopio (w en rad/s) ----
#define KP_W             0.6f
#define KI_W             3.0f
#define W_INT_MAX        0.8f
#define T_OLVIDO_W       0.25f    // s, la integral se va olvidando. Sin esto lo que junto en
                                  // la curva lo sigue girando en la recta y se sale de la linea

// ---- lazo de velocidad por rueda (encoders) ----
#define KP_RUEDA         3.0f     // unidades de motor por mm/s de error
#define KI_RUEDA         15.0f    // unidades de motor por mm de error acumulado
#define VENTANA_VEL      5        // ciclos para medir la velocidad (10 ms)

// ---- fusion camara + odometria ----
#define K_FUSION_XY      0.35f    // cuanto le cree a la camara en cada foto
#define K_FUSION_TH      0.4f     // en recta; en curva se baja solo (W_CONFIANZA)
#define W_CONFIANZA      2.0f     // rad/s, a este giro la foto pesa la mitad en el angulo
#define K_LATENCIA       0.1f     // que tan rapido aprende el retraso de la camara (arranca en LATENCIA_S)
#define LAT_MIN_MS       40
#define LAT_MAX_MS       400
#define K_ESCALA         0.05f    // que tan rapido aprende la escala de encoders y giroscopio
#define T_SUAVE_CAM_S    0.06f    // la correccion de cada foto se reparte en este tiempo,
                                  // asi el volante no brinca cada que llega una foto
#define HIST_ODO_N       64       // una muestra cada 10 ms, alcanza para 640 ms (LAT_MAX_MS + margen)

#endif
