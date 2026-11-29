// Parte E: angulo alfa entre la barra de sensores y la tangente al arco
#include <stdio.h>
#include "pico/stdlib.h"
#include <pololu_zumo_2040_robot.h>
#include "alpha_math.h"

#define MUESTRAS 50
#define N_CAL    5

// posicion de los sensores respecto al central, S1 (izq) a S5 (der)
// MEDIR con regla en su zumo, estos son los 15 mm del ejemplo del pdf
static const float POS_MM[NSENS] = { -30.0f, -15.0f, 0.0f, 15.0f, 30.0f };

// distancias de la esquina blanca al sensor central para calibrar
static const float RADIOS_CAL_MM[N_CAL] = { 60.0f, 90.0f, 120.0f, 150.0f, 180.0f };

static float tabla_r[NSENS][N_CAL];
static float tabla_v[NSENS][N_CAL];

static void leer_promedio(float out[NSENS]) {
    uint32_t suma[NSENS] = { 0 };
    for (int k = 0; k < MUESTRAS; k++) {
        line_sensors_read();
        for (int i = 0; i < NSENS; i++) suma[i] += line_sensors[i];
        sleep_ms(2);
    }
    for (int i = 0; i < NSENS; i++) out[i] = (float)suma[i] / MUESTRAS;
}

static void imprimir_tabla(void) {
    printf("Calibration table (radius_mm:raw)\n");
    for (int i = 0; i < NSENS; i++) {
        printf("S%d:", i + 1);
        for (int k = 0; k < N_CAL; k++) printf(" %.0f:%.0f", tabla_r[i][k], tabla_v[i][k]);
        // la lectura tiene que subir o bajar siempre
        bool sube = true, baja = true;
        for (int k = 1; k < N_CAL; k++) {
            if (tabla_v[i][k] <= tabla_v[i][k - 1]) sube = false;
            if (tabla_v[i][k] >= tabla_v[i][k - 1]) baja = false;
        }
        printf((sube || baja) ? "  ok\n" : "  NOT MONOTONIC, repeat\n");
    }
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);

    button boton_a = BUTTON_INIT(button_a_is_pressed);
    boton_a.debounce_us = 30000;

    int paso = 0;
    absolute_time_t siguiente = get_absolute_time();

    while (true) {
        bool a = button_check(&boton_a) == 1;

        if (paso < N_CAL) {
            // calibracion: barra apuntando radial, S5 hacia afuera
            if (time_reached(siguiente)) {
                siguiente = make_timeout_time_ms(1000);
                printf("Place S3 at %.0f mm from white corner, S5 pointing away. Press A\n",
                       RADIOS_CAL_MM[paso]);
            }
            if (a) {
                sleep_ms(500);  // que ya no se mueva por el dedo
                float lect[NSENS];
                leer_promedio(lect);
                for (int i = 0; i < NSENS; i++) {
                    tabla_r[i][paso] = RADIOS_CAL_MM[paso] + POS_MM[i];
                    tabla_v[i][paso] = lect[i];
                }
                paso++;
                if (paso == N_CAL) imprimir_tabla();
            }
        } else {
            if (a) {
                paso = 0;  // volver a calibrar
                continue;
            }
            if (time_reached(siguiente)) {
                siguiente = make_timeout_time_ms(500);
                float lect[NSENS], r[NSENS];
                leer_promedio(lect);
                bool ok = true;
                for (int i = 0; i < NSENS; i++) {
                    if (!radio_desde_crudo(tabla_r[i], tabla_v[i], N_CAL, lect[i], &r[i])) {
                        printf("S%d out of calibrated range (raw=%.0f)\n", i + 1, lect[i]);
                        ok = false;
                    }
                }
                float alfa, r3;
                if (ok && alpha_calcular(POS_MM, r, &alfa, &r3)) {
                    printf("r = %.1f %.1f %.1f %.1f %.1f mm | r_center=%.1f mm | alpha=%.1f deg\n",
                           r[0], r[1], r[2], r[3], r[4], r3, alfa);
                }
            }
        }
        sleep_ms(5);
    }
}
