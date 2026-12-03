// zumbador.c - Pitidos por zona de gris en el campo B
//
// El mapa de zonas son los puntos numerados de la imagen del recorrido: la zona
// del robot es la del punto etiquetado mas cercano. Las coordenadas se guardan en
// pixeles de la imagen y se pasan a mm con la esquina blanca y el lado del cuadro
// gris de mision.h (izquierda de la imagen = -x, arriba = +y).
// No probado en la pista.
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "mision.h"
#include "zumbador.h"

#define PIN_ZUMBADOR     7          // zumbador del Zumo 2040 (PWM 3B, motores = PWM 7)
#define FRECUENCIA_HZ 3000          // lejos de los tonos de mando (900 y 1200 Hz)
#define DIV_PWM          4

#define PITIDO_MS       80
#define SILENCIO_MS    100          // entre pitidos de un mismo grupo
#define GRUPO_MS       400          // minimo entre un grupo y el siguiente
#define HISTERESIS_MM   40.0f       // para no brincar de zona en la frontera

// cuadro gris en la imagen: esquina blanca (abajo a la derecha) y lado, en pixeles
#define IMG_X_BLANCA   516.0f
#define IMG_Y_BLANCA   513.0f
#define IMG_LADO       503.0f

static const struct { short px, py; unsigned char zona; } PUNTOS[] = {
    { 32,115,4}, { 42,197,4}, { 45,295,4}, { 56,383,4}, { 58,478,4},
    {138, 68,4}, {112,146,4}, {130,277,3}, {126,399,3},
    {175,131,3}, {180,212,3}, {182,295,2}, {197,401,2},
    {238, 78,3}, {234,168,3}, {250,262,2}, {255,356,2}, {262,440,1},
    {309, 69,2}, {323,143,2}, {324,240,2}, {325,357,1}, {341,460,1},
    {458, 99,2}, {413,181,2}, {415,271,2}, {423,370,1}, {424,464,1},
    {482,211,2}, {485,325,1}, {484,422,1},
};
#define N_PUNTOS ((int)(sizeof(PUNTOS) / sizeof(PUNTOS[0])))

static unsigned slice;
static uint16_t medio_ciclo;
static int zona = 0;               // zona actual, 0 = sin zona
static int anunciada = 0;          // ultima zona que ya se pito
static int faltan = 0;             // pitidos que faltan del grupo
static bool sonando = false;
static absolute_time_t t_cambio;   // cuando toca el siguiente cambio

static void sonar(bool si) {
    sonando = si;
    pwm_set_gpio_level(PIN_ZUMBADOR, si ? medio_ciclo : 0);
}

void zumbador_init(void) {
    gpio_set_function(PIN_ZUMBADOR, GPIO_FUNC_PWM);
    slice = pwm_gpio_to_slice_num(PIN_ZUMBADOR);
    uint32_t wrap = clock_get_hz(clk_sys) / (DIV_PWM * FRECUENCIA_HZ) - 1;
    medio_ciclo = (uint16_t)((wrap + 1) / 2);
    pwm_set_clkdiv_int_frac(slice, DIV_PWM, 0);
    pwm_set_wrap(slice, (uint16_t)wrap);
    sonar(false);
    pwm_set_enabled(slice, true);
    t_cambio = get_absolute_time();
}

void zumbador_posicion(float x, float y) {
    float d[5] = { INFINITY, INFINITY, INFINITY, INFINITY, INFINITY };
    const float mm_px = GRIS_LADO_MM / IMG_LADO;
    for (int i = 0; i < N_PUNTOS; i++) {
        float wx = ESQ_BLANCA_X - (IMG_X_BLANCA - PUNTOS[i].px) * mm_px;
        float wy = ESQ_BLANCA_Y + (IMG_Y_BLANCA - PUNTOS[i].py) * mm_px;
        int z = PUNTOS[i].zona;
        d[z] = fminf(d[z], hypotf(x - wx, y - wy));
    }
    int mejor = 1;
    for (int z = 2; z <= 4; z++)
        if (d[z] < d[mejor]) mejor = z;
    if (zona == 0 || (mejor != zona && d[mejor] + HISTERESIS_MM < d[zona])) {
        zona = mejor;
        printf("BEEP_ZONE %d x=%.0f y=%.0f\n", zona, x, y);
    }
}

int zumbador_zona(void) {
    return zona;
}

void zumbador_paso(bool activo) {
    if (!activo) {
        if (sonando) sonar(false);
        zona = anunciada = faltan = 0;
        return;
    }
    if (!time_reached(t_cambio)) return;

    if (sonando) {                          // termino un pitido
        sonar(false);
        faltan--;
        t_cambio = make_timeout_time_ms(faltan > 0 ? SILENCIO_MS : GRUPO_MS);
        return;
    }
    // si la zona cambio a media secuencia, primero se termina el grupo actual
    if (faltan == 0 && zona != anunciada) faltan = anunciada = zona;
    if (faltan > 0) {
        sonar(true);
        t_cambio = make_timeout_time_ms(PITIDO_MS);
    }
}
