// Prueba 1: estimar la distancia radial (S3 a la esquina blanca) en la zona de grises
// y compararla con la referencia medida con regla
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "pruebas_comun.h"

static float r_ref = RADIO_REF_MM;
static bool en_vivo = false;

static void ayuda(void) {
    printf("\nTest 1: radius estimation\n");
    printf("Commands (type + Enter):\n");
    printf("  m          run %d samples and print error stats (or press A)\n", N_REPETICIONES);
    printf("  r <mm>     set reference radius, now %.1f mm\n", r_ref);
    printf("  l          toggle live readout\n");
    printf("  c          calibrate again\n");
    printf("  t          print calibration table\n");
    printf("  h          this help\n\n");
}

static void pct(float err, float ref) {
    if (fabsf(ref) < 1.0f) printf("   n/a  ");
    else printf("%+6.2f %%", 100.0f * err / ref);
}

static void medir(void) {
    static float v_s3[N_REPETICIONES], v_fit[N_REPETICIONES];
    int n_s3 = 0, n_fit = 0;

    printf("\n=== Test 1 run: reference r = %.1f mm, %d samples ===\n", r_ref, N_REPETICIONES);
    printf("  #  | r_S3 (mm) | err (mm) | err (%%)  | r_fit (mm) | err (mm) | err (%%)\n");
    for (int k = 0; k < N_REPETICIONES; k++) {
        float lect[NSENS], r[NSENS];
        leer_promedio_us(lect);

        // estimacion principal: solo el sensor central contra su tabla
        float r3;
        bool ok3 = radio_sensor(2, lect[2], &r3);
        // la otra: ajuste con los 5 sensores (sirve con cualquier orientacion)
        float alfa, rfit;
        // aqui sin imprimir cual se salio para no romper la tabla
        bool okfit = true;
        for (int i = 0; i < NSENS; i++)
            if (!radio_sensor(i, lect[i], &r[i])) okfit = false;
        okfit = okfit && alpha_calcular(POS_MM, r, &alfa, &rfit);

        printf(" %3d | ", k + 1);
        if (ok3) {
            v_s3[n_s3++] = r3;
            printf("%9.1f | %+8.1f | ", r3, r3 - r_ref);
            pct(r3 - r_ref, r_ref);
        } else {
            printf("      ---  |    ---   |   ---   ");
        }
        printf(" | ");
        if (okfit) {
            v_fit[n_fit++] = rfit;
            printf("%10.1f | %+8.1f | ", rfit, rfit - r_ref);
            pct(rfit - r_ref, r_ref);
        } else {
            printf("       --- |    ---   |   ---");
        }
        printf("\n");
        sleep_ms(PAUSA_MUESTRA_MS);
    }
    printf("\n");
    imprimir_resumen("Radius from S3", "mm", v_s3, n_s3, r_ref);
    imprimir_resumen("Radius from 5-sensor fit", "mm", v_fit, n_fit, r_ref);
    printf("\n");
}

static void en_vivo_paso(void) {
    float lect[NSENS], r3;
    leer_promedio_us(lect);
    printf("live: S1..S5 = %.0f %.0f %.0f %.0f %.0f us", lect[0], lect[1], lect[2], lect[3], lect[4]);
    if (radio_sensor(2, lect[2], &r3)) printf(" | r_S3 = %.1f mm (ref %.1f)\n", r3, r_ref);
    else printf(" | S3 out of range\n");
}

int main(void) {
    stdio_init_all();
    pruebas_init();

    // ya no espera al monitor (algunos no mandan DTR y se quedaba aqui para siempre)
    // el aviso de calibracion se repite cada 2 s, asi que no importa llegar tarde
    sleep_ms(2000);

    printf("\nZumo 2040 - Test 1: radius estimation on the gray-level section\n");
    calibrar();
    ayuda();

    char linea[32];
    absolute_time_t siguiente = get_absolute_time();
    while (true) {
        if (boton_a_presionado()) medir();

        if (leer_linea(linea, sizeof linea)) {
            switch (linea[0]) {
            case 'm': medir(); break;
            case 'r': {
                float v = strtof(linea + 1, NULL);
                if (v > 0.0f) r_ref = v;
                printf("reference radius = %.1f mm\n", r_ref);
                break;
            }
            case 'l': en_vivo = !en_vivo; break;
            case 'c': calibrar(); break;
            case 't': imprimir_tabla(); break;
            default: ayuda(); break;
            }
        }

        if (en_vivo && time_reached(siguiente)) {
            siguiente = make_timeout_time_ms(1000);
            en_vivo_paso();
        }
        sleep_ms(5);
    }
}
