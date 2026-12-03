#include <math.h>
#include <ctype.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "pruebas_comun.h"

// lo mismo que ZumoReflectanceStage1.c, solo copiado aqui para no tocar la actividad
#define SENSOR_GPIO_MASK (0x1Fu << 18) /* GP18 a GP22 */
#define EMITTER_GPIO 26u
#define CHARGE_US 12u
#define LOW_CONFIRM_US 10u
#define TIMEOUT_US 5000u

// boton A comparte GP25 con el led amarillo, aqui el led no se usa
#define BOTON_A_GPIO 25u

static const unsigned sensor_pins[NSENS] = { 22, 21, 20, 19, 18 };

const float POS_MM[NSENS] = POS_SENSORES_MM;
static const float RADIOS_CAL[N_CAL] = RADIOS_CAL_MM;

static float tabla_r[NSENS][N_CAL];
static float tabla_v[NSENS][N_CAL];
// primer punto que sirve de cada sensor: cerca de la esquina todo se ve blanco
// y la lectura no cambia (o hasta baja), esos puntos se brincan
static int k0[NSENS];

static void sensores_init(void) {
    for (unsigned i = 0; i < NSENS; ++i) {
        gpio_init(sensor_pins[i]);
        gpio_disable_pulls(sensor_pins[i]);
        gpio_set_dir(sensor_pins[i], GPIO_IN);
    }
    // motores (GP14/GP15) y emisores de proximidad (GP16/GP17) apagados
    for (unsigned pin = 14; pin <= 17; ++pin) {
        gpio_init(pin);
        gpio_put(pin, 0);
        gpio_set_dir(pin, GPIO_OUT);
    }
    gpio_init(EMITTER_GPIO);
    gpio_put(EMITTER_GPIO, 1);
    gpio_set_dir(EMITTER_GPIO, GPIO_OUT);
    sleep_ms(2);
}

// regresa mascara de timeout, bit 0 = S1 ... bit 4 = S5
static uint32_t read_reflectance_us(uint32_t readings[NSENS]) {
    uint32_t first_low_us[NSENS] = { 0 };
    uint32_t low_candidates = 0;
    uint32_t pending = (1u << NSENS) - 1u;

    for (unsigned i = 0; i < NSENS; ++i) readings[i] = TIMEOUT_US;

    gpio_put_masked(SENSOR_GPIO_MASK, SENSOR_GPIO_MASK);
    gpio_set_dir_out_masked(SENSOR_GPIO_MASK);
    busy_wait_us_32(CHARGE_US);

    // sin interrupciones del usb mientras se mide el tiempo
    const uint32_t irq_state = save_and_disable_interrupts();
    const uint32_t start_us = time_us_32();
    gpio_set_dir_in_masked(SENSOR_GPIO_MASK);

    while (pending != 0u) {
        const uint32_t levels = gpio_get_all();
        const uint32_t elapsed_us = time_us_32() - start_us;
        if (elapsed_us >= TIMEOUT_US) break;
        for (unsigned i = 0; i < NSENS; ++i) {
            const uint32_t bit = 1u << i;
            if (!(pending & bit)) continue;
            if (levels & (1u << sensor_pins[i])) {
                low_candidates &= ~bit;
            } else if (!(low_candidates & bit)) {
                first_low_us[i] = elapsed_us;
                low_candidates |= bit;
            } else if (elapsed_us - first_low_us[i] >= LOW_CONFIRM_US) {
                readings[i] = first_low_us[i];
                pending &= ~bit;
            }
        }
    }
    restore_interrupts(irq_state);
    return pending;
}

void pruebas_init(void) {
    sensores_init();
    gpio_init(BOTON_A_GPIO);
    gpio_set_dir(BOTON_A_GPIO, GPIO_IN);
    gpio_pull_up(BOTON_A_GPIO);
}

void leer_promedio_us(float out[NSENS]) {
    uint32_t suma[NSENS] = { 0 };
    uint32_t lect[NSENS];
    for (int k = 0; k < LECTURAS_POR_MUESTRA; k++) {
        read_reflectance_us(lect);
        for (int i = 0; i < NSENS; i++) suma[i] += lect[i];
        sleep_ms(PAUSA_LECTURA_MS);
    }
    for (int i = 0; i < NSENS; i++) out[i] = (float)suma[i] / LECTURAS_POR_MUESTRA;
}

bool boton_a_presionado(void) {
    static bool antes = false;
    static uint32_t t_cambio = 0;
    bool ahora = !gpio_get(BOTON_A_GPIO);
    uint32_t t = to_ms_since_boot(get_absolute_time());
    if (ahora != antes && t - t_cambio > 30) {  // 30 ms de rebote
        antes = ahora;
        t_cambio = t;
        return ahora;
    }
    return false;
}

// algunos monitores no mandan enter (line ending en "None"), entonces si llega
// texto y luego nada por un rato tambien se toma como linea completa
#define FIN_LINEA_MS 700

static bool cerrar_linea(char *buf, int *n) {
    buf[*n] = '\0';
    *n = 0;
    // quita espacios del inicio y pasa la primera letra a minuscula
    char *p = buf;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == '\0') return false;
    if (p != buf) memmove(buf, p, strlen(p) + 1);
    buf[0] = (char)tolower((unsigned char)buf[0]);
    printf("> %s\n", buf);  // eco para ver que si llego
    return true;
}

bool leer_linea(char *buf, int max) {
    static int n = 0;
    static uint32_t t_ultimo = 0;
    int c;
    while ((c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
        t_ultimo = to_ms_since_boot(get_absolute_time());
        if (c == '\r' || c == '\n') {
            if (n == 0) continue;  // enter suelto o el \n despues del \r
            return cerrar_linea(buf, &n);
        }
        if (n < max - 1) buf[n++] = (char)c;
    }
    if (n > 0 && to_ms_since_boot(get_absolute_time()) - t_ultimo > FIN_LINEA_MS)
        return cerrar_linea(buf, &n);
    return false;
}

// se queda con el tramo final de la tabla que siempre va en la misma direccion
// (lo normal es que el tiempo suba al alejarse de la esquina)
static void recortar_inicio(void) {
    for (int i = 0; i < NSENS; i++) {
        int k = N_CAL - 1;
        bool sube = tabla_v[i][k] > tabla_v[i][k - 1];
        while (k > 0) {
            float d = tabla_v[i][k] - tabla_v[i][k - 1];
            if (sube ? d <= 0.0f : d >= 0.0f) break;
            k--;
        }
        k0[i] = k;
    }
}

void imprimir_tabla(void) {
    printf("\nCalibration table (radius_mm:time_us), points in () are skipped\n");
    for (int i = 0; i < NSENS; i++) {
        printf("S%d:", i + 1);
        for (int k = 0; k < N_CAL; k++) {
            if (k < k0[i]) printf(" (%.0f:%.0f)", tabla_r[i][k], tabla_v[i][k]);
            else printf(" %.0f:%.0f", tabla_r[i][k], tabla_v[i][k]);
        }
        int n = N_CAL - k0[i];
        if (n >= 3) printf("  ok, uses %.0f to %.0f mm\n", tabla_r[i][k0[i]], tabla_r[i][N_CAL - 1]);
        else printf("  ONLY %d USEFUL POINTS, repeat calibration\n", n);
    }
    // para pegar en CAL_FIJA_US de config_pruebas.h
    printf("\nPaste into config_pruebas.h to skip calibration:\n");
    printf("#define CAL_FIJA_US { \\\n");
    for (int i = 0; i < NSENS; i++) {
        printf("    {");
        for (int k = 0; k < N_CAL; k++) printf(" %.0f%s", tabla_v[i][k], k < N_CAL - 1 ? "," : "");
        printf(" }, \\\n");
    }
    printf("}\n\n");
}

void calibrar(void) {
    // el robot ve derecho hacia afuera de la esquina (barra tangente, alfa = 0)
    // asi todos los sensores quedan casi al mismo radio, sqrt(R^2 + s^2)
    for (int i = 0; i < NSENS; i++)
        for (int k = 0; k < N_CAL; k++)
            tabla_r[i][k] = sqrtf(RADIOS_CAL[k] * RADIOS_CAL[k] + POS_MM[i] * POS_MM[i]);

#if USAR_CAL_FIJA
    // la tabla fija solo se usa al arrancar, con 'c' ya se calibra de verdad
    static bool al_arrancar = true;
    if (al_arrancar) {
        al_arrancar = false;
        static const float fija[NSENS][N_CAL] = CAL_FIJA_US;
        for (int i = 0; i < NSENS; i++)
            for (int k = 0; k < N_CAL; k++) tabla_v[i][k] = fija[i][k];
        printf("Using fixed calibration from config_pruebas.h (type c to recalibrate)\n");
        recortar_inicio();
        imprimir_tabla();
        return;
    }
#endif

    char linea[32];
    printf("\n=== Calibration ===\n");
    printf("Robot on the ruler line, facing straight AWAY from the white corner\n");
    printf("(sensor bar across the line, S3 on the mark).\n");
    for (int k = 0; k < N_CAL; k++) {
        absolute_time_t aviso = get_absolute_time();
        while (true) {
            if (time_reached(aviso)) {
                aviso = make_timeout_time_ms(2000);
                printf("[cal %d/%d] Place S3 at %.0f mm from the white corner, then press A or Enter\n",
                       k + 1, N_CAL, RADIOS_CAL[k]);
            }
            if (boton_a_presionado() || leer_linea(linea, sizeof linea)) break;
            sleep_ms(5);
        }
        sleep_ms(500);  // que ya no se mueva por el dedo
        float lect[NSENS];
        leer_promedio_us(lect);
        for (int i = 0; i < NSENS; i++) tabla_v[i][k] = lect[i];
        printf("  S1..S5 = %.0f %.0f %.0f %.0f %.0f us\n",
               lect[0], lect[1], lect[2], lect[3], lect[4]);
    }
    recortar_inicio();
    imprimir_tabla();
}

bool radio_sensor(int i, float lectura_us, float *r_mm) {
    return radio_desde_crudo(tabla_r[i] + k0[i], tabla_v[i] + k0[i], N_CAL - k0[i],
                             lectura_us, r_mm);
}

bool radios_todos(const float lect[NSENS], float r[NSENS]) {
    bool ok = true;
    for (int i = 0; i < NSENS; i++) {
        if (!radio_sensor(i, lect[i], &r[i])) {
            printf("  S%d out of calibrated range (%.0f us)\n", i + 1, lect[i]);
            ok = false;
        }
    }
    return ok;
}

estad_t estadistica(const float *v, int n, float ref) {
    estad_t e = { 0 };
    if (n <= 0) return e;
    float suma = 0, suma_abs = 0, suma_cuad = 0;
    for (int k = 0; k < n; k++) {
        float err = v[k] - ref;
        suma += v[k];
        suma_abs += fabsf(err);
        suma_cuad += err * err;
        if (fabsf(err) > e.err_max) e.err_max = fabsf(err);
    }
    e.media = suma / n;
    float var = 0;
    for (int k = 0; k < n; k++) var += (v[k] - e.media) * (v[k] - e.media);
    e.desv = n > 1 ? sqrtf(var / (n - 1)) : 0.0f;
    e.err_medio = e.media - ref;
    e.err_abs_medio = suma_abs / n;
    e.rmse = sqrtf(suma_cuad / n);
    return e;
}

// porcentaje contra la referencia, si la ref es casi 0 no tiene sentido
static void imprimir_pct(const char *txt, float err, float ref) {
    if (fabsf(ref) < 1.0f) printf("  %-22s n/a (reference ~0)\n", txt);
    else printf("  %-22s %.2f %%\n", txt, 100.0f * err / fabsf(ref));
}

void imprimir_resumen(const char *nombre, const char *unidad,
                      const float *v, int n, float ref) {
    estad_t e = estadistica(v, n, ref);
    printf("--- %s summary (%d valid samples) ---\n", nombre, n);
    if (n == 0) {
        printf("  no valid samples, check calibration range\n");
        return;
    }
    printf("  reference              %.2f %s\n", ref, unidad);
    printf("  mean estimate          %.2f %s\n", e.media, unidad);
    printf("  std dev                %.2f %s\n", e.desv, unidad);
    printf("  bias (mean - ref)      %+.2f %s\n", e.err_medio, unidad);
    imprimir_pct("bias percent", e.err_medio, ref);
    printf("  mean abs error         %.2f %s\n", e.err_abs_medio, unidad);
    imprimir_pct("mean abs error percent", e.err_abs_medio, ref);
    printf("  RMSE                   %.2f %s\n", e.rmse, unidad);
    printf("  max abs error          %.2f %s\n", e.err_max, unidad);
}
