#ifndef CONFIG_H
#define CONFIG_H

// ---- robot (calibrar en la pista) ----
#define MMS_POR_UNIDAD   0.10f   // mm/s que avanza el zumo por cada unidad de motor
#define ANCHO_ORUGAS_MM  98.0f   // ancho efectivo, subirlo si gira menos de lo pedido
#define V_MAX_RUEDA      550.0f  // mm/s, tope por rueda

// ---- camara ----
#define LATENCIA_S       0.15f   // retraso camara -> wifi -> CAN
#define TIMEOUT_CAM_MS   500
#define SALTO_MAX_MM     200.0f  // lecturas que brincan mas que esto se ignoran

// ---- controlador ----
#define K_ANGULO         5.0f    // 1/s
#define K_LATERAL        0.012f  // 1/mm
#define ADELANTO_FF_S    0.08f   // anticipa la curva que viene
#define V_MIN            80.0f   // mm/s
#define W_MAX            6.0f    // rad/s
#define GIRO_EN_SITIO    (60.0f * DEG2RAD)
#define E_FRENO_MM       120.0f  // entre mas desviado va, mas lento

// ---- waypoints ----
#define CAMBIO_MM        10.0f   // cambia de tramo un poco antes de llegar
#define RADIO_WP_MM      90.0f   // distancia para dar por alcanzado un punto
#define FUERA_PISTA_MM   150.0f
#define ARRANQUE_MAX_MM  120.0f  // que tan lejos de P14 se permite arrancar

// ---- parte A ----
#define DISTANCIA_A_MM   500.0f

// velocidades: recta, curva 180, curva 90 (mm/s), acel, frenado (mm/s^2)
// parte D: ir subiendo estos valores hasta que ya se salga de la pista
// (referencia mas rapida: 400, 240, 200, 700, 500)
#define PERFIL          { 220.0f, 150.0f, 130.0f, 400.0f, 350.0f }

#endif
