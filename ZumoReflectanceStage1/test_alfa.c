// Prueba 2: estimar el angulo alfa (barra de sensores contra la tangente al arco)
// en la zona de grises y compararlo con la referencia puesta con transportador
//
// convencion (la misma de alpha_math.h):
//   alfa = 0    barra tangente, el robot ve directo hacia afuera de la esquina blanca
//   alfa = +30  robot girado 30 grados a su izquierda desde ahi, girando sobre S3
//   alfa = -30  lo mismo hacia la derecha
//
// para la demo: S3 se queda siempre en la misma marca, solo se gira el robot
// se escribe el angulo real (a 30 y enter) y mide solo, igual que la prueba 1
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "pruebas_comun.h"

// marca donde se deja S3 para toda la prueba, tiene que ser una de las de la
// calibracion (con 100 mm el gris casi no cambia en el lado cercano a la esquina
// y el angulo no se ve), a 120 mm los 5 sensores quedan en la parte con pendiente
#ifndef RADIO_TEST_ALFA_MM
#define RADIO_TEST_ALFA_MM 120.0f
#endif

#define MAX_REG 16

typedef struct {
    float ref;
    float est;
    float desv;
    float radio;
} reg_t;

static reg_t reg[MAX_REG];
static int n_reg = 0;

static float a_ref = 0.0f;
static bool ref_puesta = false;  // no se mide hasta que escriban el angulo real
static bool en_vivo = false;
static bool detalle = false;

static void ayuda(void) {
    printf("\nTest 2: alpha-angle estimation (gray-level section)\n");
    printf("S3 stays on the %.0f mm mark. Only the robot is turned, about S3.\n", (double)RADIO_TEST_ALFA_MM);
    printf("alpha = 0: facing straight away from the white corner\n");
    printf("alpha = +phi: turned phi deg to the LEFT, alpha = -phi: to the RIGHT\n");
    printf("Set the robot at an angle (protractor) and type it:\n");
    printf("  a <deg>    real angle, measures right away (example: a 30, a -20)\n");
    printf("  m          measure again with the same angle (or press A)\n");
    printf("  s          table with all the measurements so far\n");
    printf("  x          clear that table\n");
    printf("  l          live readout while you turn the robot\n");
    printf("  v          show every sample (now %s)\n", detalle ? "on" : "off");
    printf("  t          print calibration table\n");
    printf("  h          this help\n\n");
}

static void aviso_ref(void) {
    printf("Type the real angle first, for example: a 30  (S3 on the %.0f mm mark)\n",
           (double)RADIO_TEST_ALFA_MM);
}

// los 5 radios y el ajuste, sin imprimir nada (en la demo estorba)
static bool estimar(const float lect[NSENS], float r[NSENS], float *alfa, float *r3) {
    for (int i = 0; i < NSENS; i++)
        if (!radio_sensor(i, lect[i], &r[i])) return false;
    return alpha_calcular(POS_MM, r, alfa, r3);
}

// porcentaje contra la referencia, con referencia 0 no se puede
static void imprimir_pct(float err, float ref) {
    if (fabsf(ref) < 1.0f) printf("n/a");
    else printf("%+.2f %%", (double)(100.0f * err / fabsf(ref)));
}

static void medir(void) {
    static float v_a[N_REPETICIONES], v_r[N_REPETICIONES];
    int n = 0;

    // un segundo para que el robot deje de moverse despues de picar el boton
    sleep_ms(1000);
    printf("\nMeasuring at reference alpha = %+.1f deg (%d samples)...\n", (double)a_ref, N_REPETICIONES);
    if (detalle)
        printf("  #  | alpha (deg) | err (deg) | r_center (mm) | r1..r5 (mm)\n");
    for (int k = 0; k < N_REPETICIONES; k++) {
        float lect[NSENS], r[NSENS], alfa, r3;
        leer_promedio_us(lect);
        bool ok = estimar(lect, r, &alfa, &r3);
        if (ok) {
            v_a[n] = alfa;
            v_r[n] = r3;
            n++;
        }
        if (detalle) {
            if (ok) printf(" %3d | %11.1f | %+9.1f | %13.1f | %.0f %.0f %.0f %.0f %.0f\n", k + 1,
                           (double)alfa, (double)(alfa - a_ref), (double)r3,
                           (double)r[0], (double)r[1], (double)r[2], (double)r[3], (double)r[4]);
            else printf(" %3d |         --- (a sensor is outside the calibrated range)\n", k + 1);
        }
        sleep_ms(PAUSA_MUESTRA_MS);
    }

    if (n * 2 < N_REPETICIONES) {
        printf("Only %d of %d samples were valid: a sensor is outside its calibrated range.\n",
               n, N_REPETICIONES);
        printf("Check that S3 is on the %.0f mm mark and the angle is not too big (t shows the table).\n",
               (double)RADIO_TEST_ALFA_MM);
        return;
    }

    estad_t e = estadistica(v_a, n, a_ref);
    estad_t er = estadistica(v_r, n, 0.0f);
    printf("\n================ TEST 2 RESULT ================\n");
    printf("  Reference angle  : %+.1f deg\n", (double)a_ref);
    printf("  Estimated angle  : %+.1f deg   (std %.1f deg, %d samples)\n",
           (double)e.media, (double)e.desv, n);
    printf("  Error            : %+.1f deg  (", (double)e.err_medio);
    imprimir_pct(e.err_medio, a_ref);
    printf(")\n");
    printf("  Absolute error   : %.1f deg\n", (double)fabsf(e.err_medio));
    printf("  S3 radius (fit)  : %.1f mm\n", (double)er.media);
    printf("================================================\n");

    if (detalle) imprimir_resumen("Alpha", "deg", v_a, n, a_ref);

    if (n_reg < MAX_REG) {
        reg[n_reg].ref = a_ref;
        reg[n_reg].est = e.media;
        reg[n_reg].desv = e.desv;
        reg[n_reg].radio = er.media;
        n_reg++;
    } else {
        printf("(table is full, type x to clear it)\n");
    }
}

static void imprimir_registro(void) {
    if (n_reg == 0) {
        printf("No measurements yet.\n");
        return;
    }
    printf("\n  #  | Reference (deg) | Estimate (deg) | Error (deg) | Error (%%)\n");
    float suma = 0;
    for (int i = 0; i < n_reg; i++) {
        float err = reg[i].est - reg[i].ref;
        suma += fabsf(err);
        printf(" %3d | %+15.1f | %+14.1f | %+11.1f | ", i + 1, (double)reg[i].ref,
               (double)reg[i].est, (double)err);
        imprimir_pct(err, reg[i].ref);
        printf("\n");
    }
    printf("  Mean absolute error over %d angles: %.1f deg\n\n", n_reg, (double)(suma / n_reg));
}

static void en_vivo_paso(void) {
    float lect[NSENS], r[NSENS], alfa, r3;
    leer_promedio_us(lect);
    if (estimar(lect, r, &alfa, &r3))
        printf("live: alpha = %+.1f deg | S3 radius = %.0f mm | r = %.0f %.0f %.0f %.0f %.0f\n",
               (double)alfa, (double)r3, (double)r[0], (double)r[1], (double)r[2],
               (double)r[3], (double)r[4]);
    else
        printf("live: a sensor is outside the calibrated range (S1..S5 = %.0f %.0f %.0f %.0f %.0f us)\n",
               (double)lect[0], (double)lect[1], (double)lect[2], (double)lect[3], (double)lect[4]);
}

int main(void) {
    stdio_init_all();
    pruebas_init();

    // no se espera al monitor, el aviso se repite hasta que pase algo
    sleep_ms(2000);

    printf("\nZumo 2040 - Test 2: alpha-angle estimation on the gray-level section\n");
    calibrar();
    ayuda();

    char linea[32];
    absolute_time_t siguiente = get_absolute_time();
    bool sin_actividad = true;
    absolute_time_t reaviso = make_timeout_time_ms(3000);
    while (true) {
        if (sin_actividad && time_reached(reaviso)) {
            reaviso = make_timeout_time_ms(3000);
            printf("Test 2 ready (type h for help). ");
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
            case 'a': {
                char *fin;
                float v = strtof(linea + 1, &fin);
                if (fin != linea + 1 && v >= -90.0f && v <= 90.0f) {
                    a_ref = v;
                    ref_puesta = true;
                    medir();
                } else {
                    printf("Usage: a <deg> between -90 and 90, for example: a 30\n");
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
