// Prueba 1: estimar la distancia radial (S3 a la esquina blanca) en la zona de grises
// y compararla con la referencia medida con regla
//
// para la demo: se pone el robot en una posicion, se escribe el radio real
// (r 105 y enter) y mide solo, imprime el resultado con el error
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "pruebas_comun.h"

#define MAX_REG 16

// cada medicion queda guardada para la tabla final (comando s)
typedef struct {
    float ref;
    float est;
    float desv;
    bool con_ajuste;
} reg_t;

static reg_t reg[MAX_REG];
static int n_reg = 0;

static float r_ref = RADIO_REF_MM;
static bool ref_puesta = false;  // no se mide hasta que escriban el radio real
static bool en_vivo = false;
static bool detalle = false;     // 1 = imprime las 20 muestras una por una

static void ayuda(void) {
    printf("\nTest 1: radius estimation (gray-level section)\n");
    printf("Put S3 on the point, facing away from the white corner, measure the\n");
    printf("real radius with the ruler and type it:\n");
    printf("  r <mm>     real radius, measures right away (example: r 105)\n");
    printf("  m          measure again with the same radius (or press A)\n");
    printf("  s          table with all the measurements so far\n");
    printf("  x          clear that table\n");
    printf("  l          live readout, move the robot and watch the estimate\n");
    printf("  v          show every sample (now %s)\n", detalle ? "on" : "off");
    printf("  t          print calibration table\n");
    printf("  h          this help\n\n");
}

static void aviso_ref(void) {
    printf("Type the real radius first, for example: r 105\n");
}

// radio con S3 solo y con el ajuste de los 5 sensores
static void estimar(const float lect[NSENS], float *r3, bool *ok3, float *rfit, bool *okfit) {
    float r[NSENS], alfa;
    *ok3 = radio_sensor(2, lect[2], r3);
    bool todos = true;
    for (int i = 0; i < NSENS; i++)
        if (!radio_sensor(i, lect[i], &r[i])) todos = false;
    *okfit = todos && alpha_calcular(POS_MM, r, &alfa, rfit);
}

static void medir(void) {
    static float v_s3[N_REPETICIONES], v_fit[N_REPETICIONES];
    int n_s3 = 0, n_fit = 0;

    // un segundo para que el robot deje de moverse despues de picar el boton
    sleep_ms(1000);
    printf("\nMeasuring at reference r = %.1f mm (%d samples)...\n", r_ref, N_REPETICIONES);
    if (detalle) {
        printf("  #  | r_S3 (mm) | err (mm) | err (%%)  | r_fit (mm) | err (mm) | err (%%)\n");
    }
    for (int k = 0; k < N_REPETICIONES; k++) {
        float lect[NSENS], r3, rfit;
        bool ok3, okfit;
        leer_promedio_us(lect);
        estimar(lect, &r3, &ok3, &rfit, &okfit);
        if (ok3) v_s3[n_s3++] = r3;
        if (okfit) v_fit[n_fit++] = rfit;

        if (detalle) {
            printf(" %3d | ", k + 1);
            if (ok3) printf("%9.1f | %+8.1f | %+6.2f %% | ", r3, r3 - r_ref, 100.0f * (r3 - r_ref) / r_ref);
            else printf("      ---  |    ---   |   ---    | ");
            if (okfit) printf("%10.1f | %+8.1f | %+6.2f %%\n", rfit, rfit - r_ref, 100.0f * (rfit - r_ref) / r_ref);
            else printf("       --- |    ---   |   ---\n");
        }
        sleep_ms(PAUSA_MUESTRA_MS);
    }

    // el numero grande es el ajuste de los 5 sensores, si alguno se sale de
    // la tabla se usa el sensor central solo
    const float *v;
    int n;
    const char *metodo;
    bool con_ajuste;
    if (n_fit * 2 >= N_REPETICIONES) {
        v = v_fit; n = n_fit; con_ajuste = true;
        metodo = "5-sensor fit";
    } else if (n_s3 > 0) {
        v = v_s3; n = n_s3; con_ajuste = false;
        metodo = "middle sensor (S3) only";
    } else {
        printf("No valid samples: S3 is outside the calibrated range. Check the position (t shows the table).\n");
        return;
    }

    estad_t e = estadistica(v, n, r_ref);
    float pct = 100.0f * e.err_medio / r_ref;
    printf("\n================ TEST 1 RESULT ================\n");
    printf("  Reference radius : %.1f mm\n", r_ref);
    printf("  Estimated radius : %.1f mm   (std %.1f mm, %d samples)\n", e.media, e.desv, n);
    printf("  Error            : %+.1f mm  (%+.2f %%)\n", e.err_medio, pct);
    printf("  Absolute error   : %.1f mm  (%.2f %%)\n", fabsf(e.err_medio), fabsf(pct));
    printf("  Method           : %s\n", metodo);
    printf("================================================\n");

    if (detalle) {
        imprimir_resumen("Radius from S3", "mm", v_s3, n_s3, r_ref);
        imprimir_resumen("Radius from 5-sensor fit", "mm", v_fit, n_fit, r_ref);
    }

    if (n_reg < MAX_REG) {
        reg[n_reg].ref = r_ref;
        reg[n_reg].est = e.media;
        reg[n_reg].desv = e.desv;
        reg[n_reg].con_ajuste = con_ajuste;
        n_reg++;
    } else {
        printf("(table is full, type x to clear it)\n");
    }
}

// tabla con todas las posiciones medidas
static void imprimir_registro(void) {
    if (n_reg == 0) {
        printf("No measurements yet.\n");
        return;
    }
    printf("\n  #  | Reference (mm) | Estimate (mm) | Error (mm) | Error (%%)\n");
    float suma_mm = 0, suma_pct = 0;
    for (int i = 0; i < n_reg; i++) {
        float err = reg[i].est - reg[i].ref;
        float pct = 100.0f * err / reg[i].ref;
        suma_mm += fabsf(err);
        suma_pct += fabsf(pct);
        printf(" %3d | %14.1f | %13.1f | %+10.1f | %+8.2f%s\n", i + 1, reg[i].ref, reg[i].est,
               err, pct, reg[i].con_ajuste ? "" : "  (S3 only)");
    }
    printf("  Mean absolute error over %d positions: %.1f mm (%.2f %%)\n\n",
           n_reg, suma_mm / n_reg, suma_pct / n_reg);
}

static void en_vivo_paso(void) {
    float lect[NSENS], r3, rfit;
    bool ok3, okfit;
    leer_promedio_us(lect);
    estimar(lect, &r3, &ok3, &rfit, &okfit);
    if (!ok3 && !okfit) {
        printf("live: outside the calibrated range\n");
        return;
    }
    float est = okfit ? rfit : r3;
    printf("live: radius = %.1f mm (%s)", est, okfit ? "5-sensor fit" : "S3 only");
    if (ref_puesta)
        printf(" | ref %.1f mm | error %+.1f mm (%+.2f %%)", r_ref, est - r_ref,
               100.0f * (est - r_ref) / r_ref);
    printf("\n");
}

int main(void) {
    stdio_init_all();
    pruebas_init();

    // no se espera al monitor, el aviso se repite hasta que pase algo
    sleep_ms(2000);

    printf("\nZumo 2040 - Test 1: radius estimation on the gray-level section\n");
    calibrar();
    ayuda();

    char linea[32];
    absolute_time_t siguiente = get_absolute_time();
    bool sin_actividad = true;
    absolute_time_t reaviso = make_timeout_time_ms(3000);
    while (true) {
        if (sin_actividad && time_reached(reaviso)) {
            reaviso = make_timeout_time_ms(3000);
            printf("Test 1 ready (type h for help). ");
            aviso_ref();
        }

        if (boton_a_presionado()) {
            sin_actividad = false;
            if (ref_puesta) medir();
            else aviso_ref();
        }

        if (leer_linea(linea, sizeof linea)) {
            sin_actividad = false;
            switch (linea[0]) {
            case 'r': {
                char *fin;
                float v = strtof(linea + 1, &fin);
                if (fin != linea + 1 && v > 0.0f && v < 400.0f) {
                    r_ref = v;
                    ref_puesta = true;
                    medir();
                } else {
                    printf("Usage: r <mm>, for example: r 105\n");
                }
                break;
            }
            case 'm':
                if (ref_puesta) medir();
                else aviso_ref();
                break;
            case 's': imprimir_registro(); break;
            case 'x': n_reg = 0; printf("Table cleared.\n"); break;
            case 'v':
                detalle = !detalle;
                printf("Every sample: %s\n", detalle ? "on" : "off");
                break;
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
