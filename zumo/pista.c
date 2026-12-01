#include <math.h>
#include <string.h>
#include "pista.h"
#include "config_rapido.h"

static float limitar(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static float curv_tramo(const segmento_t *s) {
    if (s->barrido == 0.0f) return 0.0f;
    return (s->barrido > 0 ? 1.0f : -1.0f) / s->radio;
}

// igual que proyectar() de route.c: avance sobre el tramo, error lateral (+ izq)
// y angulo del camino en ese punto
static void proyectar(const segmento_t *s, float x, float y,
                      float *avance, float *lateral, float *th_camino) {
    if (s->barrido == 0.0f) {
        float ux = (s->bx - s->ax) / s->largo;
        float uy = (s->by - s->ay) / s->largo;
        *avance    = (x - s->ax) * ux + (y - s->ay) * uy;
        *lateral   = ux * (y - s->ay) - uy * (x - s->ax);
        *th_camino = atan2f(uy, ux);
        return;
    }
    float dir = s->barrido > 0 ? 1.0f : -1.0f;
    float phi = atan2f(y - s->cy, x - s->cx);
    float phi_a = atan2f(s->ay - s->cy, s->ax - s->cx);
    float d = wrap_pi(phi - phi_a) * dir;
    float hueco = (2.0f * PI_F - fabsf(s->barrido)) / 2.0f;
    if (d < -hueco) d += 2.0f * PI_F;
    *avance    = s->radio * d;
    *lateral   = dir * (s->radio - hypotf(x - s->cx, y - s->cy));
    *th_camino = phi + dir * PI_F / 2.0f;
}

// punto a t mm desde el inicio del tramo. Si t se pasa del largo sigue derecho
// por la tangente del final (sirve para el lookahead del ultimo tramo)
static inline void punto_en(const segmento_t *s, float t, float *x, float *y) {
    if (s->barrido == 0.0f) {
        float k = t / s->largo;
        *x = s->ax + (s->bx - s->ax) * k;
        *y = s->ay + (s->by - s->ay) * k;
        return;
    }
    float dir = s->barrido > 0 ? 1.0f : -1.0f;
    float extra = 0.0f;
    if (t > s->largo) { extra = t - s->largo; t = s->largo; }
    float phi_a = atan2f(s->ay - s->cy, s->ax - s->cx);
    float phi = phi_a + dir * t / s->radio;
    *x = s->cx + s->radio * cosf(phi);
    *y = s->cy + s->radio * sinf(phi);
    if (extra > 0.0f) {
        float th = phi + dir * PI_F / 2.0f;
        *x += extra * cosf(th);
        *y += extra * sinf(th);
    }
}

static int tramo_en(const pista_t *p, float s) {
    int k = 0;
    while (k < p->base.n - 1 && s >= p->s_ini[k + 1]) k++;
    return k;
}

void pista_armar(pista_t *p, const waypoint_t *wp, int n, int inicio, float hand) {
    memset(p, 0, sizeof(*p));
    ruta_vuelta(&p->base, wp, n, inicio, hand);

    for (int k = 0; k < p->base.n; k++)
        p->s_ini[k + 1] = p->s_ini[k] + p->base.seg[k].largo;
    p->total = p->s_ini[p->base.n];

    p->ds = PERFIL_DS_MM;
    if (p->total / p->ds + 1 > PERFIL_MAX) p->ds = p->total / (PERFIL_MAX - 1);
    p->np = (int)(p->total / p->ds) + 1;

    // 1) tope por curvatura: friccion lateral y que la rueda de afuera no se sature
    static float tope[PERFIL_MAX];
    for (int i = 0; i < p->np; i++) {
        float k = fabsf(curv_tramo(&p->base.seg[tramo_en(p, i * p->ds)]));
        float v = V_RECTA;
        if (k > 0.0f) {
            v = fminf(v, sqrtf(A_LAT / k));
            v = fminf(v, V_MAX_RUEDA / (1.0f + k * ANCHO_ORUGAS_MM / 2.0f));
        }
        tope[i] = v;
    }
    // el robot empieza a girar un poco antes de la curva (lookahead o feedforward),
    // asi que la velocidad de curva se pide desde ahi
    for (int i = 0; i < p->np; i++) p->vmax[i] = tope[i];
    for (int i = 0; i < p->np; i++) {
        if (tope[i] >= V_RECTA) continue;
#if CONTROL_STANLEY
        // con stanley empieza a girar cuando el feedforward ve la curva
        float L = T_FF_S * tope[i] + 30.0f;
#else
        float L = fminf(LOOK_MIN_MM + LOOK_K_S * tope[i], LOOK_MAX_MM);
#endif
        for (int j = i - (int)(L / p->ds); j < i; j++)
            if (j >= 0) p->vmax[j] = fminf(p->vmax[j], tope[i]);
    }

    // 2) hacia atras: frenado. 3) hacia adelante: aceleracion
    p->vmax[p->np - 1] = fminf(p->vmax[p->np - 1], V_FINAL);
    for (int i = p->np - 2; i >= 0; i--)
        p->vmax[i] = fminf(p->vmax[i], sqrtf(p->vmax[i + 1] * p->vmax[i + 1] + 2.0f * A_FRENO * p->ds));
    p->vmax[0] = fminf(p->vmax[0], V_ARRANQUE);
    for (int i = 1; i < p->np; i++)
        p->vmax[i] = fminf(p->vmax[i], sqrtf(p->vmax[i - 1] * p->vmax[i - 1] + 2.0f * A_ACEL * p->ds));

    float t = 0.0f;
    for (int i = 1; i < p->np; i++) t += 2.0f * p->ds / (p->vmax[i] + p->vmax[i - 1]);
    p->t_estimado = t;
}

static float perfil_en(const pista_t *p, float s) {
    float f = s / p->ds;
    if (f <= 0.0f) return p->vmax[0];
    int i = (int)f;
    if (i >= p->np - 1) return p->vmax[p->np - 1];
    float r = f - i;
    return p->vmax[i] + (p->vmax[i + 1] - p->vmax[i]) * r;
}

ruta_estado_t pista_paso(pista_t *p, pose_t pose, float v,
                         float *v_obj, float *kappa, float *e_th) {
    ruta_t *r = &p->base;
    const segmento_t *s;
    float avance, lateral, th_camino;
    *v_obj = 0.0f;
    *kappa = 0.0f;
    *e_th = 0.0f;

    // 1) avance de tramo, sin parar: hay que pasar a menos de RADIO_WP_MM del punto
    while (true) {
        s = &r->seg[r->actual];
        proyectar(s, pose.x, pose.y, &avance, &lateral, &th_camino);
        float falta = s->largo - avance;
        if (hypotf(pose.x - s->bx, pose.y - s->by) < RADIO_WP_MM) p->tocado = true;

        if (falta <= CAMBIO_MM && p->tocado) {
            if (r->actual == r->n - 1) return RUTA_TERMINADA;
            r->actual++;
            p->tocado = false;
            continue;
        }
        // se paso de largo sin tocar el punto, no se vale saltarlo
        if (falta < -RADIO_WP_MM) return RUTA_PERDIDA;
        break;
    }
    p->lateral = lateral;
    r->error_lat = lateral;
    if (fabsf(lateral) > FUERA_PISTA_MM) return RUTA_PERDIDA;

    float s_robot = p->s_ini[r->actual] + limitar(avance, 0.0f, s->largo);
    float err_cam;   // error de angulo en el marco de la camara, para frenar

#if CONTROL_STANLEY
    // 2) stanley: el angulo que deberia llevar es el del camino, mas una
    // correccion que lo regresa a la linea. Con atan(k*e/v) el regreso tarda
    // lo mismo a cualquier velocidad, asi no se pasa al salir de las curvas
    float corr = atanf(K_LAT_ST * lateral / (v + V_SUAVE_ST));
    err_cam = wrap_pi(th_camino - corr - pose.th);
    *e_th = r->hand * err_cam;

    // feedforward: la curvatura que viene, adelantada por el retraso de los motores
    float s_ff = s_robot + v * T_FF_S;
    int k = r->actual;
    while (k < r->n - 1 && s_ff > p->s_ini[k + 1]) k++;
    *kappa = r->hand * curv_tramo(&r->seg[k]);
    p->alfa = 0.0f;
#else
    // 2) pure pursuit: punto a L mm adelante sobre la ruta
    float L = limitar(LOOK_MIN_MM + LOOK_K_S * v, LOOK_MIN_MM, LOOK_MAX_MM);
    float s_obj = s_robot + L;
    int k = r->actual;
    while (k < r->n - 1 && s_obj > p->s_ini[k + 1]) k++;
    float px, py;
    punto_en(&r->seg[k], s_obj - p->s_ini[k], &px, &py);

    float dx = px - pose.x, dy = py - pose.y;
    float c = cosf(pose.th), sn = sinf(pose.th);
    float xl =  c * dx + sn * dy;      // adelante del robot
    float yl = -sn * dx + c * dy;      // a su izquierda (en el marco de la camara)
    float d2 = dx * dx + dy * dy;
    if (d2 < 1.0f) d2 = 1.0f;
    p->alfa = atan2f(yl, xl);
    *kappa = r->hand * 2.0f * yl / d2;
    // en una curva bien seguida el punto queda chueco por geometria (asin(L*k/2)),
    // eso no cuenta como error
    float alfa_ok = asinf(limitar(L * curv_tramo(s) / 2.0f, -1.0f, 1.0f));
    err_cam = wrap_pi(p->alfa - alfa_ok);
#endif
    p->e_th = err_cam;

    // 3) velocidad: el perfil un poco adelante, y mas lento si va desviado
    float vo = perfil_en(p, s_robot + v * T_ANTICIPO_S);
    vo *= limitar(1.0f - fabsf(lateral) / E_FRENO_MM, 0.6f, 1.0f);
    vo *= limitar(cosf(err_cam), 0.4f, 1.0f);
    if (vo < V_MIN) vo = V_MIN;
    *v_obj = vo;
    return RUTA_SIGUIENDO;
}
