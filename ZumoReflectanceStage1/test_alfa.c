// Prueba 2: estimar el angulo alfa (barra de sensores contra la tangente al arco)
// en la zona de grises y compararlo con la referencia puesta con transportador
//
// convencion (la misma de alpha_math.h):
//   alfa = 0    barra tangente, el robot ve directo hacia afuera de la esquina blanca
//   alfa = +90  barra radial con S5 lejos de la esquina (esquina a la izq del robot)
//   alfa = -90  barra radial con S1 lejos de la esquina (esquina a la der del robot)
// girar el robot a la izquierda un angulo phi desde alfa = 0 da alfa = +phi
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "pruebas_comun.h"

static float a_ref = ALFA_REF_DEG;
static bool en_vivo = false;

static void ayuda(void) {
    printf("\nTest 2: alpha-angle estimation\n");
    printf("alpha = 0: robot facing straight away from the white corner\n");
    printf("alpha = +phi: robot turned phi deg to its LEFT from there (about S3)\n");
    printf("Commands (type + Enter):\n");
    printf("  m          run %d samples and print error stats (or press A)\n", N_REPETICIONES);
    printf("  a <deg>    set reference alpha, now %.1f deg\n", a_ref);
    printf("  l          toggle live readout\n");
    printf("  c          calibrate again\n");
    printf("  t          print calibration table\n");
    printf("  h          this help\n\n");
}

static void medir(void) {
    static float v_a[N_REPETICIONES], v_r[N_REPETICIONES];
    int n = 0;

    printf("\n=== Test 2 run: reference alpha = %.1f deg, %d samples ===\n", a_ref, N_REPETICIONES);
    printf("  #  | alpha (deg) | err (deg) | err (%%)  | r_center (mm) | r1..r5 (mm)\n");
    for (int k = 0; k < N_REPETICIONES; k++) {
        float lect[NSENS], r[NSENS], alfa, r3;
        leer_promedio_us(lect);

        printf(" %3d | ", k + 1);
        if (radios_todos(lect, r) && alpha_calcular(POS_MM, r, &alfa, &r3)) {
            v_a[n] = alfa;
            v_r[n] = r3;
            n++;
            printf("%11.1f | %+9.1f | ", alfa, alfa - a_ref);
            if (fabsf(a_ref) < 1.0f) printf("   n/a  ");
            else printf("%+6.2f %%", 100.0f * (alfa - a_ref) / fabsf(a_ref));
            printf(" | %13.1f | %.0f %.0f %.0f %.0f %.0f\n", r3, r[0], r[1], r[2], r[3], r[4]);
        } else {
            printf("        --- (sample skipped)\n");
        }
        sleep_ms(PAUSA_MUESTRA_MS);
    }
    printf("\n");
    imprimir_resumen("Alpha", "deg", v_a, n, a_ref);
    // el radio tambien sale del ajuste, se imprime nomas para ver que es coherente
    estad_t er = estadistica(v_r, n, 0.0f);
    if (n > 0) printf("  r_center mean %.1f mm, std %.1f mm\n", er.media, er.desv);
    printf("\n");
}

static void en_vivo_paso(void) {
    float lect[NSENS], r[NSENS], alfa, r3;
    leer_promedio_us(lect);
    printf("live: S1..S5 = %.0f %.0f %.0f %.0f %.0f us", lect[0], lect[1], lect[2], lect[3], lect[4]);
    if (radios_todos(lect, r) && alpha_calcular(POS_MM, r, &alfa, &r3))
        printf(" | r = %.0f %.0f %.0f %.0f %.0f | alpha = %.1f deg (ref %.1f)\n",
               r[0], r[1], r[2], r[3], r[4], alfa, a_ref);
    else
        printf(" | no estimate\n");
}

int main(void) {
    stdio_init_all();
    pruebas_init();

    // ya no espera al monitor (algunos no mandan DTR y se quedaba aqui para siempre)
    // el aviso de calibracion se repite cada 2 s, asi que no importa llegar tarde
    sleep_ms(2000);

    printf("\nZumo 2040 - Test 2: alpha-angle estimation on the gray-level section\n");
    calibrar();
    ayuda();

    char linea[32];
    absolute_time_t siguiente = get_absolute_time();
    while (true) {
        if (boton_a_presionado()) medir();

        if (leer_linea(linea, sizeof linea)) {
            switch (linea[0]) {
            case 'm': medir(); break;
            case 'a': {
                char *fin;
                float v = strtof(linea + 1, &fin);
                if (fin != linea + 1 && v >= -90.0f && v <= 90.0f) a_ref = v;
                else printf("alpha must be between -90 and 90 deg\n");
                printf("reference alpha = %.1f deg\n", a_ref);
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
