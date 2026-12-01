#include <math.h>
#include "estimador.h"
#include "config_rapido.h"

typedef struct {
    uint32_t t;
    float x, y, th;
    float d_acum, g_acum;   // distancia y giro crudos acumulados (sin escala), para la autocalibracion
} muestra_t;

static pose_t est;
static muestra_t hist[HIST_ODO_N];
static int hist_i;
static uint32_t t_ultima_muestra;
// correccion de la ultima foto que falta por aplicar (se reparte en T_SUAVE_CAM_S)
static float falta_x, falta_y, falta_th;

// autocalibracion: si los encoders o el giroscopio miden de mas o de menos,
// la camara lo nota foto tras foto y aqui se va ajustando la escala
static float escala_enc = 1.0f, escala_giro = 1.0f;
static float d_acum, g_acum;                     // crudos, sin escala
static float x_foto_ant, y_foto_ant, th_foto_ant;
static float d_foto_ant, g_foto_ant;             // d_acum y g_acum cuando se tomo la foto anterior
static bool hay_foto_ant;
static float hand_ult = 1.0f;
// retraso de la camara, arranca con LATENCIA_S y se ajusta solo en las curvas
static float latencia_s = LATENCIA_S;

static void guardar(uint32_t t_us) {
    hist[hist_i] = (muestra_t){ t_us, est.x, est.y, est.th, d_acum, g_acum };
    hist_i = (hist_i + 1) % HIST_ODO_N;
    t_ultima_muestra = t_us;
}

void est_init(pose_t inicial, uint32_t t_us) {
    est = inicial;
    d_acum = g_acum = 0.0f;
    for (int i = 0; i < HIST_ODO_N; i++) hist[i] = (muestra_t){ t_us, est.x, est.y, est.th, 0.0f, 0.0f };
    hist_i = 0;
    t_ultima_muestra = t_us;
    falta_x = falta_y = falta_th = 0.0f;
    hay_foto_ant = false;
    // las escalas no se reinician, lo aprendido en una vuelta sirve para la siguiente
}

static void corregir(float ex, float ey, float et) {
    est.x += ex;
    est.y += ey;
    est.th = wrap_pi(est.th + et);
    // tambien el historial, para no corregir dos veces lo mismo
    for (int i = 0; i < HIST_ODO_N; i++) {
        hist[i].x += ex;
        hist[i].y += ey;
        hist[i].th += et;
    }
}

void est_odometria(float ds, float dth, float hand, uint32_t t_us) {
    // aplica un pedazo de la correccion de la camara en cada ciclo
    const float f = (DT_US / 1e6f) / T_SUAVE_CAM_S;
    if (falta_x != 0.0f || falta_y != 0.0f || falta_th != 0.0f) {
        float ex = falta_x * f, ey = falta_y * f, et = falta_th * f;
        falta_x -= ex;
        falta_y -= ey;
        falta_th -= et;
        if (fabsf(falta_x) < 0.05f && fabsf(falta_y) < 0.05f && fabsf(falta_th) < 1e-4f)
            falta_x = falta_y = falta_th = 0.0f;
        corregir(ex, ey, et);
    }

    hand_ult = hand;
    d_acum += ds;
    g_acum += dth;
    ds *= escala_enc;
    dth *= escala_giro;

    float dth_cam = hand * dth;
    float th_medio = est.th + dth_cam / 2.0f;
    est.x += ds * cosf(th_medio);
    est.y += ds * sinf(th_medio);
    est.th = wrap_pi(est.th + dth_cam);
    // una muestra cada 10 ms es suficiente para la latencia de la camara
    if ((uint32_t)(t_us - t_ultima_muestra) >= 10000u) guardar(t_us);
}

// muestra del historial mas cercana al tiempo t_us
static int buscar(uint32_t t_us) {
    int mejor = (hist_i - 1 + HIST_ODO_N) % HIST_ODO_N;
    uint32_t mejor_dif = 0xFFFFFFFFu;
    for (int k = 0; k < HIST_ODO_N; k++) {
        int j = (hist_i - 1 - k + 2 * HIST_ODO_N) % HIST_ODO_N;
        int32_t dif = (int32_t)(hist[j].t - t_us);
        uint32_t a = dif < 0 ? (uint32_t)(-dif) : (uint32_t)dif;
        if (a < mejor_dif) { mejor_dif = a; mejor = j; }
        if (dif < 0) break;   // ya vamos hacia atras de la foto
    }
    return mejor;
}

// en una curva el angulo cambia rapido, asi que se nota cual momento del
// historial se parece mas a la foto: ese es el retraso real de la camara
static void ajustar_latencia(pose_t cam, uint32_t t_llegada_us) {
    int j_ahora = buscar(t_llegada_us - (uint32_t)(latencia_s * 1e6f));
    int j_antes = buscar(t_llegada_us - (uint32_t)(latencia_s * 1e6f) - 60000u);
    // solo si en esos 60 ms giro bastante (mas de ~2 rad/s)
    if (fabsf(hist[j_ahora].g_acum - hist[j_antes].g_acum) < 0.12f) return;

    float mejor_err = 1e9f;
    float mejor_lat = latencia_s;
    for (int ms = LAT_MIN_MS; ms <= LAT_MAX_MS; ms += 10) {
        int j = buscar(t_llegada_us - (uint32_t)ms * 1000u);
        float e = fabsf(wrap_pi(cam.th - hist[j].th));
        if (e < mejor_err) { mejor_err = e; mejor_lat = ms / 1000.0f; }
    }
    latencia_s += K_LATENCIA * (mejor_lat - latencia_s);
}

void est_camara(pose_t cam, uint32_t t_llegada_us) {
    ajustar_latencia(cam, t_llegada_us);
    int mejor = buscar(t_llegada_us - (uint32_t)(latencia_s * 1e6f));

    // autocalibracion: cuanto se movio segun la camara entre dos fotos contra
    // cuanto dijeron los encoders y el giroscopio en ese mismo rato (crudo).
    // Solo con tramos largos, si no el ruido de la camara la mueve de mas
    float d_odo = hist[mejor].d_acum - d_foto_ant;
    float g_odo = hand_ult * (hist[mejor].g_acum - g_foto_ant);
    if (hay_foto_ant) {
        if (d_odo > 40.0f) {
            float r = hypotf(cam.x - x_foto_ant, cam.y - y_foto_ant) / d_odo;
            if (r > 0.6f && r < 1.4f) escala_enc += K_ESCALA * (r - escala_enc);
        }
        if (fabsf(g_odo) > 0.5f) {
            float r = wrap_pi(cam.th - th_foto_ant) / g_odo;
            if (r > 0.7f && r < 1.3f) escala_giro += K_ESCALA * (r - escala_giro);
        }
    }
    x_foto_ant = cam.x;
    y_foto_ant = cam.y;
    th_foto_ant = cam.th;
    d_foto_ant = hist[mejor].d_acum;
    g_foto_ant = hist[mejor].g_acum;
    hay_foto_ant = true;

    // lo que falte de la foto anterior ya viene incluido en este error, se reemplaza
    falta_x  = K_FUSION_XY * (cam.x - hist[mejor].x);
    falta_y  = K_FUSION_XY * (cam.y - hist[mejor].y);
    // el angulo de la foto en plena curva depende mucho de que el retraso este bien
    // (a 4 rad/s, 50 ms de error son 11 grados), asi que ahi se le cree menos.
    // En las rectas se le cree mas y ahi se endereza
    int j_antes = buscar(hist[mejor].t - 60000u);
    float w_foto = fabsf(hist[mejor].g_acum - hist[j_antes].g_acum) / 0.06f;
    float confianza = 1.0f / (1.0f + (w_foto / W_CONFIANZA) * (w_foto / W_CONFIANZA));
    falta_th = K_FUSION_TH * confianza * wrap_pi(cam.th - hist[mejor].th);
}

pose_t est_pose(void) { return est; }
float est_escala_enc(void) { return escala_enc; }
float est_escala_giro(void) { return escala_giro; }
float est_latencia(void) { return latencia_s; }
