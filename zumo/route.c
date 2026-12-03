#include <math.h>
#include <string.h>
#include "route.h"
#include "config.h"

float wrap_pi(float a) {
    while (a > PI_F)   a -= 2.0f * PI_F;
    while (a <= -PI_F) a += 2.0f * PI_F;
    return a;
}

static float limitar(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

// arma un tramo de A a B, si barrido != 0 es un arco de circulo
static segmento_t crear_segmento(float ax, float ay, float bx, float by,
                                 float barrido, int destino) {
    segmento_t s = { .ax = ax, .ay = ay, .bx = bx, .by = by,
                     .barrido = barrido, .wp_destino = destino };
    float dx = bx - ax, dy = by - ay;
    float cuerda = sqrtf(dx * dx + dy * dy);

    if (barrido == 0.0f || cuerda < 1.0f) {
        s.barrido = 0.0f;
        s.largo = cuerda;
        return s;
    }

    float mitad = fabsf(barrido) / 2.0f;
    s.radio = cuerda / (2.0f * sinf(mitad));
    // el centro queda sobre la mediatriz de la cuerda
    float h = s.radio * cosf(mitad) * (barrido > 0 ? 1.0f : -1.0f);
    s.cx = (ax + bx) / 2.0f - dy / cuerda * h;
    s.cy = (ay + by) / 2.0f + dx / cuerda * h;
    s.largo = s.radio * fabsf(barrido);
    return s;
}

void ruta_vuelta(ruta_t *r, const waypoint_t *wp, int n, int inicio, float hand) {
    memset(r, 0, sizeof(*r));
    r->hand = hand;
    // un tramo por waypoint, empezando y terminando en el punto de inicio
    for (int k = 0; k < n && k < MAX_SEG; k++) {
        int i = (inicio + k) % n;
        int j = (i + 1) % n;
        r->seg[k] = crear_segmento(wp[i].x_mm, wp[i].y_mm, wp[j].x_mm, wp[j].y_mm,
                                   hand * wp[i].giro_deg * DEG2RAD, j + 1);
        r->n++;
    }
}

void ruta_lista(ruta_t *r, const waypoint_t *wp, int n, float hand) {
    memset(r, 0, sizeof(*r));
    r->hand = hand;
    // un tramo entre cada par de puntos seguidos, sin cerrar la vuelta
    for (int i = 0; i + 1 < n && r->n < MAX_SEG; i++) {
        r->seg[r->n] = crear_segmento(wp[i].x_mm, wp[i].y_mm, wp[i + 1].x_mm, wp[i + 1].y_mm,
                                      hand * wp[i].giro_deg * DEG2RAD, i + 1);
        r->n++;
    }
}

void ruta_recta(ruta_t *r, float x0, float y0, float x1, float y1, float hand) {
    memset(r, 0, sizeof(*r));
    r->hand = hand;
    r->seg[0] = crear_segmento(x0, y0, x1, y1, 0.0f, 0);
    r->n = 1;
}

// ubica al robot sobre el tramo: avance, error lateral (+ izq) y angulo del camino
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

    float dist = hypotf(x - s->cx, y - s->cy);
    *avance    = s->radio * d;
    *lateral   = dir * (s->radio - dist);
    *th_camino = phi + dir * PI_F / 2.0f;
}

static float vel_tramo(const segmento_t *s, const perfil_t *p) {
    float g = fabsf(s->barrido);
    if (g == 0.0f) return p->v_recta;
    return g > 135.0f * DEG2RAD ? p->v_curva180 : p->v_curva90;
}

static float curvatura(const segmento_t *s) {
    if (s->barrido == 0.0f) return 0.0f;
    return (s->barrido > 0 ? 1.0f : -1.0f) / s->radio;
}

ruta_estado_t ruta_paso(ruta_t *r, pose_t p, const perfil_t *perf, float dt,
                        float *v, float *w) {
    float avance, lateral, th_camino;
    const segmento_t *s;
    *v = 0.0f;
    *w = 0.0f;

    // 1) en que tramo vamos y si ya llegamos al siguiente waypoint
    while (true) {
        s = &r->seg[r->actual];
        proyectar(s, p.x, p.y, &avance, &lateral, &th_camino);

        bool ultimo = r->actual == r->n - 1;
        float falta = s->largo - avance;
        float dist_destino = hypotf(p.x - s->bx, p.y - s->by);

        if (falta <= CAMBIO_MM && dist_destino < RADIO_WP_MM) {
            if (ultimo) return RUTA_TERMINADA;
            r->actual++;
            continue;
        }
        // se paso de largo sin tocar el punto, no se vale saltarlo
        if (falta < -RADIO_WP_MM) return RUTA_PERDIDA;
        break;
    }

    r->error_lat = lateral;
    if (fabsf(lateral) > FUERA_PISTA_MM) return RUTA_PERDIDA;

    // 2) giro: angulo deseado = camino + correccion lateral
    float th_des = th_camino - atanf(K_LATERAL * lateral);
    float err = wrap_pi(th_des - p.th);

    // si esta muy chueco primero se acomoda en su lugar
    if (fabsf(err) > GIRO_EN_SITIO) {
        r->v = 0.0f;
        *w = r->hand * limitar(K_ANGULO * err, -3.0f, 3.0f);
        return RUTA_SIGUIENDO;
    }

    // 3) velocidad: frena antes de las curvas y antes del final
    float falta = s->largo - avance;
    if (falta < 0.0f) falta = 0.0f;
    bool ultimo = r->actual == r->n - 1;
    float v_sig = ultimo ? V_MIN : vel_tramo(&r->seg[r->actual + 1], perf);
    float v_obj = fminf(vel_tramo(s, perf),
                        sqrtf(v_sig * v_sig + 2.0f * perf->frenado * falta));
    v_obj *= limitar(1.0f - fabsf(lateral) / E_FRENO_MM, 0.5f, 1.0f);
    v_obj *= limitar(cosf(err), 0.5f, 1.0f);
    if (v_obj < V_MIN) v_obj = V_MIN;

    if (v_obj > r->v) r->v = fminf(r->v + perf->acel * dt, v_obj);
    else              r->v = v_obj;

    // 4) curvatura del arco (anticipada) + correccion
    float k = curvatura(s);
    if (!ultimo && avance + r->v * ADELANTO_FF_S > s->largo)
        k = curvatura(&r->seg[r->actual + 1]);

    float w_cam = r->v * k + K_ANGULO * err;
    *v = r->v;
    *w = r->hand * limitar(w_cam, -W_MAX, W_MAX);
    return RUTA_SIGUIENDO;
}

void ruedas(float v, float w, float *v_izq, float *v_der) {
    float izq = v - w * ANCHO_ORUGAS_MM / 2.0f;
    float der = v + w * ANCHO_ORUGAS_MM / 2.0f;
    // si una satura se escalan las dos para no cambiar el radio de la curva
    float mayor = fmaxf(fabsf(izq), fabsf(der));
    if (mayor > V_MAX_RUEDA) {
        izq *= V_MAX_RUEDA / mayor;
        der *= V_MAX_RUEDA / mayor;
    }
    *v_izq = izq;
    *v_der = der;
}

void hist_limpiar(hist_t *h) {
    memset(h, 0, sizeof(*h));
}

void hist_guardar(hist_t *h, float v, float w) {
    h->v[h->i] = v;
    h->w[h->i] = w;
    h->i = (h->i + 1) % HIST_N;
}

// la foto de la camara es vieja, se le suma lo que el robot se movio desde entonces
pose_t hist_predecir(const hist_t *h, pose_t p, float atraso_s, float dt, float hand) {
    int n = (int)(atraso_s / dt + 0.5f);
    if (n > HIST_N) n = HIST_N;
    for (int k = n; k > 0; k--) {
        int j = (h->i - k + HIST_N) % HIST_N;
        float dth = hand * h->w[j] * dt;
        float th_medio = p.th + dth / 2.0f;
        p.x += h->v[j] * cosf(th_medio) * dt;
        p.y += h->v[j] * sinf(th_medio) * dt;
        p.th = wrap_pi(p.th + dth);
    }
    return p;
}
