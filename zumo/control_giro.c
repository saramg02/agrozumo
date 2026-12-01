#include "control_giro.h"
#include "config_rapido.h"

static float limitar(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

void control_giro_reset(control_giro_t *c) {
    c->integral = 0.0f;
}

float control_giro_paso(control_giro_t *c, float w_ref, float w_med, bool hay_giro, float dt) {
    if (!hay_giro) return w_ref;
    float e_w = w_ref - w_med;
    // la integral se olvida sola: corrige el derrape mientras dura la curva,
    // pero al salir ya no sigue empujando hacia el lado de la curva
    c->integral -= c->integral * dt / T_OLVIDO_W;
    c->integral = limitar(c->integral + e_w * dt, -W_INT_MAX, W_INT_MAX);
    return w_ref + KP_W * e_w + KI_W * c->integral;
}
