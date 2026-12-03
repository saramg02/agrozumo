#ifndef ROUTE_H
#define ROUTE_H

#include <stdbool.h>

#define PI_F      3.14159265f
#define DEG2RAD   (PI_F / 180.0f)
#define RAD2DEG   (180.0f / PI_F)
#define MAX_SEG   64
#define HIST_N    64

typedef struct {
    float x_mm, y_mm;
    float ang_deg;   // angulo que dio la camara al capturar el punto
    float giro_deg;  // curva que empieza en este punto (+ izq, - der, 0 = recta)
} waypoint_t;

typedef struct {
    float x, y;  // mm
    float th;    // rad, ya en el marco de la camara
} pose_t;

typedef struct {
    float ax, ay, bx, by;
    float cx, cy, radio;  // solo curvas
    float barrido;        // rad con signo, 0 = recta
    float largo;
    int wp_destino;       // renglon de la tabla al que llega (desde 1), 0 en la prueba de 50 cm
} segmento_t;

typedef struct {
    float v_recta, v_curva180, v_curva90;  // mm/s
    float acel, frenado;                   // mm/s^2
} perfil_t;

typedef struct {
    segmento_t seg[MAX_SEG];
    int n, actual;
    float hand;       // +1 normal, -1 si la camara ve el plano en espejo
    float v;          // velocidad que llevamos
    float error_lat;  // ultimo error lateral, para imprimir
} ruta_t;

// comandos pasados, sirven para compensar el retraso de la camara
typedef struct {
    float v[HIST_N], w[HIST_N];
    int i;
} hist_t;

typedef enum { RUTA_SIGUIENDO, RUTA_TERMINADA, RUTA_PERDIDA } ruta_estado_t;

float wrap_pi(float a);

void ruta_vuelta(ruta_t *r, const waypoint_t *wp, int n, int inicio, float hand);
// camino abierto: del punto 0 al n-1, sin regresar al inicio
void ruta_lista(ruta_t *r, const waypoint_t *wp, int n, float hand);
void ruta_recta(ruta_t *r, float x0, float y0, float x1, float y1, float hand);

// v en mm/s, w en rad/s (+ = girar a la izquierda en la vida real)
ruta_estado_t ruta_paso(ruta_t *r, pose_t p, const perfil_t *perf, float dt,
                        float *v, float *w);

void ruedas(float v, float w, float *v_izq, float *v_der);

void hist_limpiar(hist_t *h);
void hist_guardar(hist_t *h, float v, float w);
pose_t hist_predecir(const hist_t *h, pose_t p, float atraso_s, float dt, float hand);

#endif
