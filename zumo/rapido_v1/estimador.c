#include <math.h>
#include "estimador.h"
#include "config_rapido.h"

typedef struct {
    uint32_t t;
    float x, y, th;
} muestra_t;

static pose_t est;
static muestra_t hist[HIST_ODO_N];
static int hist_i;
static uint32_t t_ultima_muestra;

static void guardar(uint32_t t_us) {
    hist[hist_i] = (muestra_t){ t_us, est.x, est.y, est.th };
    hist_i = (hist_i + 1) % HIST_ODO_N;
    t_ultima_muestra = t_us;
}

void est_init(pose_t inicial, uint32_t t_us) {
    est = inicial;
    for (int i = 0; i < HIST_ODO_N; i++) hist[i] = (muestra_t){ t_us, est.x, est.y, est.th };
    hist_i = 0;
    t_ultima_muestra = t_us;
}

void est_odometria(float ds, float dth, float hand, uint32_t t_us) {
    float dth_cam = hand * dth;
    float th_medio = est.th + dth_cam / 2.0f;
    est.x += ds * cosf(th_medio);
    est.y += ds * sinf(th_medio);
    est.th = wrap_pi(est.th + dth_cam);
    // una muestra cada 10 ms es suficiente para la latencia de la camara
    if ((uint32_t)(t_us - t_ultima_muestra) >= 10000u) guardar(t_us);
}

void est_camara(pose_t cam, uint32_t t_foto_us) {
    // busca la muestra mas cercana a cuando se tomo la foto
    int mejor = (hist_i - 1 + HIST_ODO_N) % HIST_ODO_N;
    uint32_t mejor_dif = 0xFFFFFFFFu;
    for (int k = 0; k < HIST_ODO_N; k++) {
        int j = (hist_i - 1 - k + 2 * HIST_ODO_N) % HIST_ODO_N;
        int32_t dif = (int32_t)(hist[j].t - t_foto_us);
        uint32_t a = dif < 0 ? (uint32_t)(-dif) : (uint32_t)dif;
        if (a < mejor_dif) { mejor_dif = a; mejor = j; }
        if (dif < 0) break;   // ya vamos hacia atras de la foto
    }

    float ex = K_FUSION_XY * (cam.x - hist[mejor].x);
    float ey = K_FUSION_XY * (cam.y - hist[mejor].y);
    float et = K_FUSION_TH * wrap_pi(cam.th - hist[mejor].th);

    // se corrige la pose y tambien el historial, para no corregir dos veces lo mismo
    est.x += ex;
    est.y += ey;
    est.th = wrap_pi(est.th + et);
    for (int i = 0; i < HIST_ODO_N; i++) {
        hist[i].x += ex;
        hist[i].y += ey;
        hist[i].th = wrap_pi(hist[i].th + et);
    }
}

pose_t est_pose(void) { return est; }
